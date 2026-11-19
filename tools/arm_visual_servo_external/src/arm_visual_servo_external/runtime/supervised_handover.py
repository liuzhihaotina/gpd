"""Fail-closed handover launcher boundary.

This is an orchestration/admission layer, not a live device launcher. It has
no signal, subprocess, serial, ROS, SSH, or device-open operation. Production
execution is deliberately unavailable until a separately reviewed backend is
implemented. The fake backend is an injected test double only.
"""
from dataclasses import dataclass, asdict
from enum import Enum
from typing import Any


class LaunchDenied(RuntimeError):
    pass


class LaunchPhase(str, Enum):
    CREATED = 'CREATED'
    PARKED = 'PARKED'
    PREFLIGHTED = 'PREFLIGHTED'
    OWNER_OPEN = 'OWNER_OPEN'
    READS_DONE = 'READS_DONE'
    OWNER_CLOSED = 'OWNER_CLOSED'
    HOLD = 'HOLD'


@dataclass(frozen=True)
class LauncherSpec:
    authorization_id: str
    session_id: str
    boot_id: str
    device_path: str
    mode: str = 'static_read_only'
    backend: str = 'fake_only'
    live_action_enabled: bool = False
    auto_resume_old_owner: bool = False
    expected_read_order: tuple = (6, 5, 4, 3, 2, 1)


def validate_launcher_spec(spec: LauncherSpec) -> dict:
    reasons = []
    if not isinstance(spec, LauncherSpec):
        return {'accepted': False, 'execution_allowed': False,
                'reasons': ['wrong_spec_type']}
    for name in ('authorization_id', 'session_id', 'boot_id', 'device_path'):
        if not isinstance(getattr(spec, name), str) or not getattr(spec, name).strip():
            reasons.append(name + '_missing')
    if spec.mode != 'static_read_only':
        reasons.append('static_read_only_mode_required')
    if spec.backend != 'fake_only':
        reasons.append('production_backend_not_implemented')
    if spec.device_path.startswith('/dev/'):
        reasons.append('real_device_path_denied_by_offline_launcher')
    if spec.live_action_enabled is not False:
        reasons.append('live_action_path_enabled')
    if spec.auto_resume_old_owner is not False:
        reasons.append('auto_resume_forbidden')
    if tuple(spec.expected_read_order) != (6, 5, 4, 3, 2, 1):
        reasons.append('fixed_read_order_required')
    return {'accepted': not reasons, 'execution_allowed': False,
            'reasons': sorted(set(reasons)), 'mode': spec.mode,
            'hardware_io_allowed': False, 'motion_authorized': False}


class StaticHandoverLauncher:
    """Run only an injected fake backend through a strict close-before-return path.

    Backend methods are intentionally narrow. A production implementation must
    live outside this module and pass an independent security review.
    """
    def __init__(self, spec: LauncherSpec, backend: Any):
        self.spec = spec
        self.backend = backend
        self.phase = LaunchPhase.CREATED
        self.events = []
        self.fault = None
        self._used = False

    def _event(self, name, **data):
        self.events.append({'event': name, **data})

    def _hold(self, reason):
        self.fault = reason
        self.phase = LaunchPhase.HOLD
        self._event('HOLD', reason=reason, auto_resume=False)
        return self.report()

    def _call(self, method, *args):
        fn = getattr(self.backend, method, None)
        if not callable(fn):
            raise LaunchDenied('backend_missing_' + method)
        return fn(*args)

    def run(self):
        if self._used:
            raise LaunchDenied('launcher_consumed_no_retry')
        self._used = True
        admission = validate_launcher_spec(self.spec)
        self._event('admission', result=admission)
        if not admission['accepted']:
            return self._hold('admission_denied:' + ';'.join(admission['reasons']))
        if getattr(self.backend, 'synthetic', None) is not True:
            return self._hold('backend_provenance_missing_or_not_synthetic')
        records = []
        owner_open_attempted = False
        try:
            if self._call('park_external') is not True:
                return self._hold('external_park_not_confirmed')
            self.phase = LaunchPhase.PARKED
            self._event('external_parked')

            if self._call('quiesce_original') is not True:
                return self._hold('original_quiesce_not_confirmed')
            if self._call('global_fd_clear') is not True:
                return self._hold('global_fd_clear_not_confirmed')
            if self._call('preflight') is not True:
                return self._hold('preflight_not_confirmed')
            self.phase = LaunchPhase.PREFLIGHTED
            self._event('preflight_passed')

            owner_open_attempted = True  # Open may partially succeed before raising.
            if self._call('open_fake_bus') is not True:
                raise LaunchDenied('fake_bus_open_not_confirmed')
            self.phase = LaunchPhase.OWNER_OPEN
            self._event('fake_owner_opened')

            for sequence, servo_id in enumerate(self.spec.expected_read_order, 1):
                row = self._call('read_position_once', servo_id, sequence)
                if not isinstance(row, dict) or row.get('servo_id') != servo_id:
                    raise LaunchDenied('read_identity_mismatch')
                if row.get('status') != 'matching_reply_received':
                    raise LaunchDenied('read_failed_no_retry')
                if row.get('synthetic') is not True:
                    raise LaunchDenied('synthetic_provenance_missing')
                records.append(dict(row))
            self.phase = LaunchPhase.READS_DONE
            self._event('six_static_reads_complete', count=len(records))
        except BaseException as exc:
            self.fault = type(exc).__name__ + ': ' + str(exc)
            self.phase = LaunchPhase.HOLD
            self._event('HOLD', reason=self.fault, auto_resume=False)
        finally:
            # Close is attempted once whenever fake open may have happened.
            if owner_open_attempted:
                try:
                    closed = self._call('close_and_verify')
                    self._event('fake_owner_close', verified=closed is True)
                    if closed is not True and self.fault is None:
                        self.fault = 'close_not_verified'
                        self.phase = LaunchPhase.HOLD
                except BaseException as exc:
                    self.fault = self.fault or ('close_failed: ' + repr(exc))
                    self.phase = LaunchPhase.HOLD
                    self._event('HOLD', reason=self.fault, auto_resume=False)
        if self.fault is None:
            self.phase = LaunchPhase.OWNER_CLOSED
            self._event('completed_fake_only', hardware_acceptance=False,
                        motion_sent=False, auto_resume=False)
        return self.report(records)

    def report(self, records=None):
        return {'schema': 'static-handover-launcher-fake-v1',
                'phase': self.phase.value, 'accepted': self.fault is None,
                'execution_allowed': False, 'hardware_io_allowed': False,
                'motion_authorized': False, 'fault': self.fault,
                'records': list(records or []), 'events': list(self.events),
                'auto_resume_allowed': False, 'synthetic': True}


class FakeStaticBackend:
    """Deterministic backend. Never opens files, devices, processes or sockets."""
    synthetic = True

    def __init__(self, *, fail=None):
        self.fail = fail
        self.calls = []
        self.opened = False
        self.closed = False

    def _ok(self, name):
        self.calls.append(name)
        if self.fail == name:
            return False
        return True

    def park_external(self): return self._ok('park_external')
    def quiesce_original(self): return self._ok('quiesce_original')
    def global_fd_clear(self): return self._ok('global_fd_clear')
    def preflight(self): return self._ok('preflight')

    def open_fake_bus(self):
        if not self._ok('open_fake_bus'):
            return False
        self.opened = True
        return True

    def read_position_once(self, servo_id, sequence):
        self.calls.append(('read_position_once', servo_id, sequence))
        if self.fail == 'read_position_once':
            return {'servo_id': servo_id, 'status': 'timeout', 'synthetic': True}
        return {'servo_id': servo_id, 'position': 500 + servo_id,
                'status': 'matching_reply_received', 'synthetic': True}

    def close_and_verify(self):
        self.calls.append('close_and_verify')
        if self.fail == 'close_and_verify':
            return False
        self.closed = True
        self.opened = False
        return True


__all__ = ['FakeStaticBackend', 'LaunchDenied', 'LaunchPhase',
           'LauncherSpec', 'StaticHandoverLauncher', 'validate_launcher_spec']
