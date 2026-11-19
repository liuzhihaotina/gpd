"""Offline-only adapter model. No authenticated production constructor exists.

This module models fixed-action ordering for synthetic tests. Booleans on an
injected object and a caller-created capability are not runtime attestation.
ProductionRemoteAdapter must never delegate to a caller-supplied RemoteOps;
real Owner open/read are separately hard-denied.
"""
from dataclasses import dataclass

from arm_visual_servo_external.remote.live_launcher_contract import READ_ORDER


class LiveCapabilityError(RuntimeError):
    pass


@dataclass(frozen=True)
class LiveCapability:
    authorization_id: str
    session_id: str
    target: str
    device_path: str = '/dev/rrc'
    mode: str = 'static_read_only'
    enabled: bool = False


class ProductionRemoteAdapter:
    """No live backend. Caller-created capability cannot approve side effects."""
    synthetic = False

    def __init__(self, *, ops, capability):
        raise LiveCapabilityError('HOLD: authenticated_live_backend_not_implemented')


class OfflineRemoteAdapter:
    """Fixed-order rehearsal only; rejects non-synthetic injected operations."""
    synthetic = True

    def __init__(self, *, ops, capability):
        if not isinstance(capability, LiveCapability):
            raise LiveCapabilityError('live capability required')
        if capability.enabled is not True:
            raise LiveCapabilityError('live capability disabled')
        if not capability.authorization_id.strip() or not capability.session_id.strip():
            raise LiveCapabilityError('authorization/session required')
        if not capability.target.strip():
            raise LiveCapabilityError('resolved target required')
        if capability.device_path != '/dev/rrc' or capability.mode != 'static_read_only':
            raise LiveCapabilityError('fixed static scope required')
        required = ('verify_target', 'observe_original_owner',
                    'quiesce_original_and_upstream', 'verify_global_fd_clear',
                    'launch_external_parked', 'authorize_external_open',
                    'observe_external_owner', 'read_position_once',
                    'close_external_and_verify')
        if any(not callable(getattr(ops, name, None)) for name in required):
            raise LiveCapabilityError('remote ops contract incomplete')
        if type(ops) is not FakeRemoteOps:
            raise LiveCapabilityError('exact_fake_remote_ops_required')
        self.ops = ops
        self.capability = capability
        self._target_verified = False
        self._original_observed = False
        self._quiesced = False
        self._fd_clear = False
        self._parked = False
        self._open_authorized = False
        self._owner_observed = False
        self._open_attempted = False
        self._closed = False
        self._read_index = 0
        self._fault = None

    def _call(self, name, *args):
        if self._fault:
            raise LiveCapabilityError(self._fault)
        return getattr(self.ops, name)(*args)

    def verify_target(self, env_name, config_path):
        if self._target_verified:
            raise LiveCapabilityError('target_verification_repeated')
        if env_name != 'ROBOT_SSH_TARGET':
            raise LiveCapabilityError('target environment name mismatch')
        result = self._call('verify_target', env_name, config_path) is True
        if result: self._target_verified = True
        return result

    def observe_original_owner(self, path):
        if not self._target_verified or self._original_observed:
            raise LiveCapabilityError('original_observation_out_of_order')
        result = self._call('observe_original_owner', path)
        if isinstance(result, dict) and result.get('valid') is True:
            self._original_observed = True
        return result

    def quiesce_original_and_upstream(self, original):
        if not self._original_observed or self._quiesced:
            raise LiveCapabilityError('quiesce_out_of_order')
        result = self._call('quiesce_original_and_upstream', original) is True
        if result: self._quiesced = True
        return result

    def verify_global_fd_clear(self, path):
        if not self._quiesced or self._fd_clear:
            raise LiveCapabilityError('fd_clear_out_of_order')
        result = self._call('verify_global_fd_clear', path) is True
        if result: self._fd_clear = True
        return result

    def launch_external_parked(self, session):
        if not self._fd_clear or self._parked:
            raise LiveCapabilityError('park_launch_out_of_order')
        if session != self.capability.session_id:
            raise LiveCapabilityError('session binding mismatch')
        result = self._call('launch_external_parked', session) is True
        if result: self._parked = True
        return result

    def authorize_external_open(self, authorization):
        if not self._parked or self._open_attempted:
            raise LiveCapabilityError('open_authorization_out_of_order')
        if authorization != self.capability.authorization_id:
            raise LiveCapabilityError('authorization binding mismatch')
        self._open_attempted = True
        result = self._call('authorize_external_open', authorization) is True
        if result: self._open_authorized = True
        return result

    def observe_external_owner(self, path):
        if not self._open_authorized or self._owner_observed:
            raise LiveCapabilityError('external_owner_observation_out_of_order')
        result = self._call('observe_external_owner', path) is True
        if result: self._owner_observed = True
        return result

    def read_position_once(self, servo_id, sequence):
        if not self._owner_observed or self._closed:
            self._fault = 'read_before_owner_observed_or_after_close'
            raise LiveCapabilityError(self._fault)
        if sequence < 1 or sequence > len(READ_ORDER) or servo_id != READ_ORDER[sequence - 1]:
            self._fault = 'read_order_invalid'
            raise LiveCapabilityError(self._fault)
        if self._read_index != sequence - 1:
            self._fault = 'read_sequence_invalid'
            raise LiveCapabilityError(self._fault)
        row = self._call('read_position_once', servo_id, sequence)
        if not isinstance(row, dict) or row.get('servo_id') != servo_id:
            self._fault = 'read_identity_invalid'
            raise LiveCapabilityError(self._fault)
        if row.get('status') != 'matching_reply_received':
            self._fault = 'read_failed_no_retry'
            raise LiveCapabilityError(self._fault)
        if row.get('source') != 'synthetic_simulated_reply':
            self._fault = 'synthetic_source_not_proven'
            raise LiveCapabilityError(self._fault)
        if row.get('synthetic') is not True:
            self._fault = 'synthetic_reply_required_for_offline_adapter'
            raise LiveCapabilityError(self._fault)
        self._read_index += 1
        return dict(row)

    def close_external_and_verify(self, path):
        if not self._open_attempted:
            raise LiveCapabilityError('close_without_open_attempt')
        if self._closed:
            return True
        # Cleanup bypasses latched operation fault; close must still be attempted.
        result = getattr(self.ops, 'close_external_and_verify')(path) is True
        if not result:
            self._fault = self._fault or 'external_close_unverified'
            return False
        self._closed = True
        return True


class FakeRemoteOps:
    """Shape-compatible test double; never contacts a target."""
    synthetic = True
    def __init__(self, *, fail=None):
        self.fail = fail
        self.calls = []
        self.closed = False

    def _ok(self, name):
        self.calls.append(name)
        return self.fail != name

    def verify_target(self, env_name, config_path): return self._ok('verify_target')
    def observe_original_owner(self, path):
        self.calls.append('observe_original_owner')
        return {'valid': self.fail != 'observe_original_owner', 'synthetic': True}
    def quiesce_original_and_upstream(self, original): return self._ok('quiesce_original_and_upstream')
    def verify_global_fd_clear(self, path): return self._ok('verify_global_fd_clear')
    def launch_external_parked(self, session): return self._ok('launch_external_parked')
    def authorize_external_open(self, authorization): return self._ok('authorize_external_open')
    def observe_external_owner(self, path): return self._ok('observe_external_owner')
    def read_position_once(self, servo_id, sequence):
        self.calls.append(('read_position_once', servo_id, sequence))
        if self.fail == 'read_position_once':
            return {'servo_id': servo_id, 'status': 'timeout', 'source': 'unavailable_no_cache_fallback', 'synthetic': True}
        if self.fail == 'synthetic_source':
            return {'servo_id': servo_id, 'status': 'matching_reply_received',
                    'source': 'matching_hardware_reply', 'synthetic': True}
        if self.fail == 'synthetic_false':
            return {'servo_id': servo_id, 'status': 'matching_reply_received',
                    'source': 'synthetic_simulated_reply', 'synthetic': False}
        return {'servo_id': servo_id, 'position': 600 + servo_id,
                'status': 'matching_reply_received',
                'source': 'synthetic_simulated_reply', 'synthetic': True}
    def close_external_and_verify(self, path):
        self.calls.append('close_external_and_verify')
        if self.fail == 'close_external_and_verify': return False
        self.closed = True
        return True


__all__ = ['FakeRemoteOps', 'LiveCapability', 'LiveCapabilityError',
           'OfflineRemoteAdapter', 'ProductionRemoteAdapter']
