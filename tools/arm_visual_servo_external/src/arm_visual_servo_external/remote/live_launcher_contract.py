"""Remote live-launcher contract, fake-adapter execution only.

Defines exact observations/actions needed for a future real static-read
launcher. This module has no SSH, subprocess, signal, serial, ROS, or device
operations. The only executable adapter supplied here is FakeRemoteAdapter.
A real adapter must be separately reviewed and explicitly enabled.
"""
from dataclasses import dataclass
from enum import Enum


READ_ORDER = (6, 5, 4, 3, 2, 1)


class ContractHold(RuntimeError):
    pass


class Phase(str, Enum):
    NEW = 'NEW'
    TARGET_VERIFIED = 'TARGET_VERIFIED'
    ORIGINAL_OBSERVED = 'ORIGINAL_OBSERVED'
    QUIESCED = 'QUIESCED'
    PORT_RELEASED = 'PORT_RELEASED'
    EXTERNAL_PARKED = 'EXTERNAL_PARKED'
    EXTERNAL_OPEN = 'EXTERNAL_OPEN'
    READS_COMPLETE = 'READS_COMPLETE'
    CLOSED = 'CLOSED'
    HOLD = 'HOLD'


@dataclass(frozen=True)
class RemoteLauncherSpec:
    authorization_id: str
    session_id: str
    target_env_name: str = 'ROBOT_SSH_TARGET'
    config_path: str = '/ws/docs/真机/tmp/commands/command_config.py'
    device_path: str = '/dev/rrc'
    mode: str = 'static_read_only'
    read_order: tuple = READ_ORDER
    retries: int = 0
    motion_enabled: bool = False
    auto_resume: bool = False


def validate_spec(spec):
    reasons = []
    if not isinstance(spec, RemoteLauncherSpec):
        return {'accepted': False, 'execution_allowed': False,
                'reasons': ['wrong_spec_type']}
    if not spec.authorization_id.strip(): reasons.append('authorization_missing')
    if not spec.session_id.strip(): reasons.append('session_missing')
    if spec.target_env_name != 'ROBOT_SSH_TARGET': reasons.append('target_env_name_invalid')
    if spec.config_path != '/ws/docs/真机/tmp/commands/command_config.py': reasons.append('config_path_invalid')
    if spec.device_path != '/dev/rrc': reasons.append('device_path_invalid')
    if spec.mode != 'static_read_only': reasons.append('static_mode_required')
    if tuple(spec.read_order) != READ_ORDER: reasons.append('fixed_read_order_required')
    if spec.retries != 0: reasons.append('retry_forbidden')
    if spec.motion_enabled is not False: reasons.append('motion_disabled_required')
    if spec.auto_resume is not False: reasons.append('auto_resume_forbidden')
    return {'accepted': not reasons, 'execution_allowed': False,
            'hardware_io_allowed': False, 'motion_authorized': False,
            'reasons': sorted(set(reasons))}


class RemoteStaticCoordinator:
    """Strict fake-adapter rehearsal of real transition phases."""
    def __init__(self, spec, adapter):
        self.spec = spec
        self.adapter = adapter
        self.phase = Phase.NEW
        self.fault = None
        self.events = []
        self._used = False
        self._opened = False
        self._open_attempted = False

    def _event(self, name, **data): self.events.append({'event': name, **data})

    def _hold(self, reason):
        self.fault = self.fault or reason
        self.phase = Phase.HOLD
        self._event('HOLD', reason=self.fault, auto_resume=False)
        return self.report()

    def _call(self, name, *args):
        fn = getattr(self.adapter, name, None)
        if not callable(fn): raise ContractHold('adapter_missing_' + name)
        return fn(*args)

    def run(self):
        if self._used: raise ContractHold('single_use_no_retry')
        self._used = True
        spec_result = validate_spec(self.spec)
        self._event('spec_validated', result=spec_result)
        if not spec_result['accepted']:
            return self._hold('spec_hold:' + ';'.join(spec_result['reasons']))
        if getattr(self.adapter, 'synthetic', None) is not True:
            return self._hold('real_adapter_not_enabled_in_offline_contract')
        try:
            if self._call('verify_target', self.spec.target_env_name, self.spec.config_path) is not True:
                raise ContractHold('target_verification_failed')
            self.phase = Phase.TARGET_VERIFIED
            self._event('target_verified', target_env_name=self.spec.target_env_name)

            original = self._call('observe_original_owner', self.spec.device_path)
            if not isinstance(original, dict) or original.get('valid') is not True:
                raise ContractHold('original_owner_observation_invalid')
            self.phase = Phase.ORIGINAL_OBSERVED
            self._event('original_owner_observed', identity_bound=True)

            if self._call('quiesce_original_and_upstream', original) is not True:
                raise ContractHold('quiesce_failed')
            self.phase = Phase.QUIESCED
            self._event('original_quiesce_observed', respawn=False)

            if self._call('verify_global_fd_clear', self.spec.device_path) is not True:
                raise ContractHold('global_fd_clear_failed')
            self.phase = Phase.PORT_RELEASED
            self._event('port_release_observed', atomic=False)

            if self._call('launch_external_parked', self.spec.session_id) is not True:
                raise ContractHold('external_park_failed')
            self.phase = Phase.EXTERNAL_PARKED
            self._event('external_parked', fd_open=False)

            self._open_attempted = True
            if self._call('authorize_external_open', self.spec.authorization_id) is not True:
                raise ContractHold('external_open_not_authorized')
            if self._call('observe_external_owner', self.spec.device_path) is not True:
                raise ContractHold('external_owner_observation_invalid')
            self.phase = Phase.EXTERNAL_OPEN
            self._opened = True
            self._event('external_owner_open_observed', unique_fd=True,
                        static_only=True)

            for sequence, servo_id in enumerate(READ_ORDER, 1):
                row = self._call('read_position_once', servo_id, sequence)
                if (not isinstance(row, dict) or row.get('servo_id') != servo_id
                        or row.get('status') != 'matching_reply_received'
                        or row.get('synthetic') is not True):
                    raise ContractHold('static_read_failed_no_retry')
            self.phase = Phase.READS_COMPLETE
            self._event('static_reads_complete', count=6)
        except ContractHold as exc:
            self._hold(str(exc))
        except BaseException as exc:
            self._hold(type(exc).__name__ + ': ' + str(exc))
        finally:
            if self._open_attempted:
                try:
                    closed = self._call('close_external_and_verify', self.spec.device_path)
                    self._event('external_close_observed', verified=closed is True)
                    if closed is not True:
                        self.fault = self.fault or 'external_close_unverified'
                        self.phase = Phase.HOLD
                except BaseException as exc:
                    self.fault = self.fault or ('close_failed:' + repr(exc))
                    self.phase = Phase.HOLD
                    self._event('HOLD', reason=self.fault, auto_resume=False)
        if self.fault is None:
            self.phase = Phase.CLOSED
            self._event('completed_fake_remote_contract', hardware_acceptance=False,
                        old_owner_auto_resume=False)
        return self.report()

    def report(self):
        return {'schema': 'remote-static-coordinator-contract-v1',
                'phase': self.phase.value, 'accepted': self.fault is None,
                'execution_allowed': False, 'hardware_io_allowed': False,
                'motion_authorized': False, 'fault': self.fault,
                'auto_resume_allowed': False, 'synthetic': True,
                'close_verified': any(e.get('event')=='external_close_observed'
                                      and e.get('verified') is True for e in self.events),
                'events': list(self.events)}


class FakeRemoteAdapter:
    synthetic = True

    def __init__(self, *, fail=None):
        self.fail = fail
        self.calls = []
        self.opened = False
        self.closed = False

    def _ok(self, name):
        self.calls.append(name)
        return self.fail != name

    def verify_target(self, env_name, config_path): return self._ok('verify_target')
    def observe_original_owner(self, path):
        self.calls.append('observe_original_owner')
        if self.fail == 'observe_original_owner': return {'valid': False}
        return {'valid': True, 'synthetic': True, 'identity_bound': True}
    def quiesce_original_and_upstream(self, original): return self._ok('quiesce_original_and_upstream')
    def verify_global_fd_clear(self, path): return self._ok('verify_global_fd_clear')
    def launch_external_parked(self, session): return self._ok('launch_external_parked')
    def authorize_external_open(self, authorization): return self._ok('authorize_external_open')
    def observe_external_owner(self, path):
        if not self._ok('observe_external_owner'): return False
        self.opened = True
        return True
    def read_position_once(self, servo_id, sequence):
        self.calls.append(('read_position_once', servo_id, sequence))
        if self.fail == 'read_position_once':
            return {'servo_id': servo_id, 'status': 'timeout', 'synthetic': True}
        return {'servo_id': servo_id, 'position': 600 + servo_id,
                'status': 'matching_reply_received', 'synthetic': True}
    def close_external_and_verify(self, path):
        self.calls.append('close_external_and_verify')
        if self.fail == 'close_external_and_verify': return False
        self.opened = False
        self.closed = True
        return True


__all__ = ['FakeRemoteAdapter', 'Phase', 'READ_ORDER',
           'RemoteLauncherSpec', 'RemoteStaticCoordinator', 'validate_spec']
