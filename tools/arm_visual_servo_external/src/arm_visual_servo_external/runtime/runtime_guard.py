"""No-I/O runtime safety model for a future supervised owner.

Models instance binding, bounded operation watchdogs, cancellation and manual
recovery evidence. It does not open devices, signal processes, launch
subprocesses, use ROS/SSH, or clear a ledger fault. Production must hold an
OS process handle (for example a pidfd) and re-observe boot/start/hash identity
through a separately reviewed backend; this module only validates injected
observations.
"""
from dataclasses import asdict, dataclass
from enum import Enum
import math


_HASH_FIELDS = ('argv_sha256', 'module_sha256', 'exe_sha256')


def _hash_ok(value):
    return (isinstance(value, str) and len(value) == 64
            and all(char in '0123456789abcdef' for char in value))


def _text_ok(value):
    return isinstance(value, str) and bool(value.strip())


@dataclass(frozen=True)
class InstanceIdentity:
    """Synthetic observation of one process instance.

    ``handle_token`` stands for an opaque supervisor-held process handle in
    this no-I/O model. It is not a real pidfd and cannot authorize a launch.
    ``owns_target`` is an observation, not an exclusivity proof.
    """
    pid: int
    boot_id: str
    start_ticks: int
    argv_sha256: str
    module_sha256: str
    exe_sha256: str
    handle_token: str
    owns_target: bool = False

    def validate(self):
        if type(self.pid) is not int or self.pid <= 0:
            return 'pid_invalid'
        if not _text_ok(self.boot_id):
            return 'boot_id_invalid'
        if type(self.start_ticks) is not int or self.start_ticks <= 0:
            return 'start_ticks_invalid'
        if any(not _hash_ok(getattr(self, field)) for field in _HASH_FIELDS):
            return 'identity_hash_invalid'
        if not _text_ok(self.handle_token):
            return 'process_handle_binding_missing'
        if type(self.owns_target) is not bool:
            return 'target_owner_observation_invalid'
        return None

    def instance_key(self):
        return (self.pid, self.boot_id, self.start_ticks,
                self.argv_sha256, self.module_sha256, self.exe_sha256,
                self.handle_token)


class InstanceBinding:
    """Bind and revalidate one process instance; never follows PID alone."""
    def __init__(self, expected: InstanceIdentity):
        reason = expected.validate() if isinstance(expected, InstanceIdentity) else 'identity_missing'
        if reason:
            raise ValueError(reason)
        self.expected = expected
        self.fault = None

    def verify(self, observed: InstanceIdentity, *, target_owner=None):
        if self.fault:
            return False
        reason = observed.validate() if isinstance(observed, InstanceIdentity) else 'identity_missing'
        if reason:
            self.fault = reason
            return False
        if observed.pid != self.expected.pid:
            self.fault = 'owner_pid_changed'
        elif observed.boot_id != self.expected.boot_id:
            self.fault = 'owner_boot_changed'
        elif observed.start_ticks != self.expected.start_ticks:
            self.fault = 'owner_start_ticks_changed'
        elif observed.argv_sha256 != self.expected.argv_sha256:
            self.fault = 'owner_argv_hash_changed'
        elif observed.module_sha256 != self.expected.module_sha256:
            self.fault = 'owner_module_hash_changed'
        elif observed.exe_sha256 != self.expected.exe_sha256:
            self.fault = 'owner_exe_hash_changed'
        elif observed.handle_token != self.expected.handle_token:
            self.fault = 'owner_handle_changed'
        elif target_owner is not None and observed.owns_target is not target_owner:
            self.fault = ('target_owner_missing' if target_owner
                          else 'target_owner_unexpected')
        if self.fault:
            return False
        return True


class WatchdogState(str, Enum):
    IDLE = 'IDLE'
    ARMED = 'ARMED'
    EXPIRED = 'EXPIRED'
    COMPLETED = 'COMPLETED'
    CANCELLED = 'CANCELLED'
    FAULT = 'FAULT'


class BoundedWatchdog:
    """Deadline model; expiry never kills/restarts a process automatically."""
    def __init__(self, *, clock, max_timeout_s=.8):
        if not callable(clock) or type(max_timeout_s) not in (int, float):
            raise ValueError('clock and numeric watchdog limit required')
        if not math.isfinite(max_timeout_s) or not 0 < max_timeout_s <= .8:
            raise ValueError('watchdog limit must be finite and <= .8 seconds')
        self.clock = clock
        self.max_timeout_s = float(max_timeout_s)
        self.state = WatchdogState.IDLE
        self.operation = None
        self.deadline = None
        self.reason = None
        self._last_now = None

    def _now(self):
        now = self.clock()
        if not isinstance(now, (int, float)) or not math.isfinite(now):
            self.state = WatchdogState.FAULT
            self.reason = 'watchdog_clock_invalid'
            raise RuntimeError(self.reason)
        if self._last_now is not None and now < self._last_now:
            self.state = WatchdogState.FAULT
            self.reason = 'watchdog_clock_reversed'
            raise RuntimeError(self.reason)
        self._last_now = now
        return float(now)

    def arm(self, operation, timeout_s):
        if self.state is WatchdogState.ARMED:
            raise RuntimeError('watchdog_already_armed')
        if not _text_ok(operation):
            raise ValueError('watchdog operation required')
        if (type(timeout_s) not in (int, float) or not math.isfinite(timeout_s)
                or not 0 < timeout_s <= self.max_timeout_s):
            raise ValueError('watchdog timeout out of bound')
        now = self._now()
        self.operation = operation
        self.deadline = now + float(timeout_s)
        self.reason = None
        self.state = WatchdogState.ARMED
        return self.status()

    def poll(self):
        if self.state is not WatchdogState.ARMED:
            return self.state is WatchdogState.ARMED
        now = self._now()
        if now >= self.deadline:
            self.state = WatchdogState.EXPIRED
            self.reason = 'watchdog_expired'
            return False
        return True

    def complete(self):
        if not self.poll():
            return False
        if self.state is not WatchdogState.ARMED:
            return False
        self.state = WatchdogState.COMPLETED
        return True

    def cancel(self, reason='cancel_requested'):
        if self.state is WatchdogState.ARMED:
            self.state = WatchdogState.CANCELLED
            self.reason = reason
            return True
        return self.state in (WatchdogState.IDLE, WatchdogState.COMPLETED,
                              WatchdogState.CANCELLED)

    def status(self):
        return {'state': self.state.value, 'operation': self.operation,
                'deadline': self.deadline, 'reason': self.reason}


class RuntimePhase(str, Enum):
    NEW = 'NEW'
    PARKED = 'PARKED'
    OWNER_OPEN = 'OWNER_OPEN'
    READ_PENDING = 'READ_PENDING'
    CANCEL_REQUESTED = 'CANCEL_REQUESTED'
    CLOSING = 'CLOSING'
    CLOSED = 'CLOSED'
    HOLD = 'HOLD'


@dataclass(frozen=True)
class ManualRecoveryEvidence:
    scan_complete: bool
    original_owner_absent: bool
    external_owner_absent: bool
    target_fd_clear: bool
    ledger_fault_retained: bool
    authorization_quarantined: bool


def review_manual_recovery(evidence):
    """Review evidence without clearing faults or authorizing a restart."""
    if not isinstance(evidence, ManualRecoveryEvidence):
        return {'reviewable': False, 'reasons': ['evidence_missing'],
                'restart_allowed': False, 'fault_clear_allowed': False}
    reasons = []
    for field in ('scan_complete', 'original_owner_absent', 'external_owner_absent',
                  'target_fd_clear', 'ledger_fault_retained',
                  'authorization_quarantined'):
        if getattr(evidence, field) is not True:
            reasons.append(field + '_not_confirmed')
    return {'reviewable': not reasons, 'reasons': sorted(reasons),
            'restart_allowed': False, 'fault_clear_allowed': False,
            'manual_admin_action_required': True}


class RuntimeGuard:
    """Stateful no-I/O gate for one fake/static-owner runtime instance."""
    def __init__(self, expected: InstanceIdentity, *, clock, read_timeout_s=.3):
        self.binding = InstanceBinding(expected)
        self.watchdog = BoundedWatchdog(clock=clock, max_timeout_s=.8)
        if (type(read_timeout_s) not in (int, float)
                or not math.isfinite(read_timeout_s) or not 0 < read_timeout_s <= .3):
            raise ValueError('read timeout out of bound')
        self.read_timeout_s = float(read_timeout_s)
        self.phase = RuntimePhase.NEW
        self.fault = None
        self.pending_servo_id = None
        self.read_index = 0
        self.owner_open_observed = False
        self.close_required = False
        self.events = []

    def _event(self, name, **data):
        self.events.append({'event': name, **data})

    def _hold(self, reason):
        self.fault = self.fault or reason
        self.phase = RuntimePhase.HOLD
        self.close_required = self.close_required or self.owner_open_observed
        self._event('HOLD', reason=self.fault, auto_resume=False,
                    manual_recovery_required=True)
        return self.report()

    def observe_parked(self, observed):
        if self.phase is not RuntimePhase.NEW:
            return self._hold('park_observation_out_of_order')
        if not self.binding.verify(observed, target_owner=False):
            return self._hold(self.binding.fault)
        self.phase = RuntimePhase.PARKED
        self._event('parked_instance_bound', pid=observed.pid,
                    start_ticks=observed.start_ticks, target_fd=False)
        return self.report()

    def observe_open(self, observed):
        if self.phase is not RuntimePhase.PARKED:
            return self._hold('open_observation_out_of_order')
        if not self.binding.verify(observed, target_owner=True):
            return self._hold(self.binding.fault)
        self.phase = RuntimePhase.OWNER_OPEN
        self.owner_open_observed = True
        self.close_required = True
        self._event('owner_open_instance_bound', pid=observed.pid,
                    start_ticks=observed.start_ticks)
        return self.report()

    def begin_read(self, servo_id, observed):
        if self.phase is not RuntimePhase.OWNER_OPEN:
            return self._hold('read_out_of_order')
        if self.pending_servo_id is not None:
            return self._hold('prior_read_outcome_missing')
        expected_id = (6, 5, 4, 3, 2, 1)[self.read_index] if self.read_index < 6 else None
        if type(servo_id) is not int or servo_id != expected_id:
            return self._hold('static_read_order_invalid')
        if not self.binding.verify(observed, target_owner=True):
            return self._hold(self.binding.fault)
        try:
            self.watchdog.arm('static_position_read_' + str(servo_id), self.read_timeout_s)
        except BaseException as exc:
            return self._hold(type(exc).__name__ + ': ' + str(exc))
        self.pending_servo_id = servo_id
        self.phase = RuntimePhase.READ_PENDING
        self._event('read_started', servo_id=servo_id, retry_allowed=False)
        return self.report()

    def poll(self):
        if self.phase is not RuntimePhase.READ_PENDING:
            return self.report()
        try:
            alive = self.watchdog.poll()
        except BaseException as exc:
            return self._hold(type(exc).__name__ + ': ' + str(exc))
        if not alive:
            return self._hold(self.watchdog.reason or 'watchdog_failed')
        return self.report()

    def finish_read(self, servo_id, observed, *, matched, status):
        if self.phase is not RuntimePhase.READ_PENDING:
            return self._hold('read_outcome_out_of_order')
        if servo_id != self.pending_servo_id:
            return self._hold('read_outcome_id_mismatch')
        if not self.binding.verify(observed, target_owner=True):
            return self._hold(self.binding.fault)
        if matched is not True or status != 'matching_reply_received':
            return self._hold('read_failed_no_retry')
        try:
            if not self.watchdog.complete():
                return self._hold(self.watchdog.reason or 'watchdog_failed')
        except BaseException as exc:
            return self._hold(type(exc).__name__ + ': ' + str(exc))
        self._event('read_finished', servo_id=servo_id, retry_allowed=False)
        self.pending_servo_id = None
        self.read_index += 1
        self.phase = RuntimePhase.OWNER_OPEN
        return self.report()

    def request_cancel(self, source='manual'):
        if not _text_ok(source):
            return self._hold('cancel_source_missing')
        if self.phase is RuntimePhase.CLOSED:
            return self.report()
        if self.phase is RuntimePhase.NEW:
            return self._hold('cancel_before_instance_observation')
        self.watchdog.cancel('cancel_requested:' + source)
        self.phase = RuntimePhase.CANCEL_REQUESTED
        self.close_required = self.close_required or self.owner_open_observed
        self._event('cancel_requested', source=source, auto_kill=False,
                    auto_resume=False)
        return self.report()

    def begin_close(self):
        if self.phase not in (RuntimePhase.OWNER_OPEN, RuntimePhase.READ_PENDING,
                              RuntimePhase.CANCEL_REQUESTED, RuntimePhase.HOLD):
            return self._hold('close_out_of_order')
        if self.phase is RuntimePhase.READ_PENDING or self.watchdog.state is WatchdogState.ARMED:
            self.watchdog.cancel('close_requested')
            self.pending_servo_id = None
        self.phase = RuntimePhase.CLOSING
        self._event('close_started', auto_resume=False)
        return self.report()

    def observe_closed(self, *, target_fd_clear, process_exited=True):
        if self.phase is not RuntimePhase.CLOSING:
            return self._hold('close_observation_out_of_order')
        if target_fd_clear is not True:
            return self._hold('target_fd_release_unverified')
        if process_exited is not True:
            return self._hold('owner_exit_unverified')
        self.phase = RuntimePhase.CLOSED
        self.close_required = False
        self._event('close_verified', process_exited=True, target_fd_clear=True,
                    restart_allowed=False, auto_resume=False)
        return self.report()

    def report(self):
        return {'schema': 'runtime-guard-no-io-v1', 'phase': self.phase.value,
                'fault': self.fault, 'pending_servo_id': self.pending_servo_id,
                'close_required': self.close_required,
                'execution_allowed': False,
                'read_allowed': self.phase is RuntimePhase.OWNER_OPEN
                                 and self.fault is None,
                'motion_authorized': False, 'auto_kill_allowed': False,
                'auto_resume_allowed': False,
                'manual_recovery_required': self.fault is not None
                    or self.phase in (RuntimePhase.CANCEL_REQUESTED,
                                      RuntimePhase.CLOSING, RuntimePhase.CLOSED),
                'watchdog': self.watchdog.status(),
                'binding_fault': self.binding.fault,
                'events': list(self.events)}


__all__ = ['BoundedWatchdog', 'InstanceBinding', 'InstanceIdentity',
           'ManualRecoveryEvidence', 'RuntimeGuard', 'RuntimePhase',
           'WatchdogState', 'review_manual_recovery']
