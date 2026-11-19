"""Read-only HostOps observation surface; all transition actions hard-denied.

This adapter ties the control-plane's initial observations to /proc-derived
records, without manufacturing module hashes or serial-exclusivity proof.
It cannot quiesce, launch, open, read, or close. Not a production HostOps.
"""
from arm_visual_servo_external.remote.host_observation import ReadOnlyHostEvidence


class ReadOnlyHostOps:
    synthetic = False
    live_capability = False

    def __init__(self, *, evidence=None, device_path='/dev/rrc'):
        if device_path != '/dev/rrc':
            raise ValueError('fixed_device_path_required')
        self.evidence = evidence or ReadOnlyHostEvidence()
        self.device_path = device_path

    def verify_target(self):
        # Boot identity is an observation, not authentication or operator
        # approval. The control helper must not turn it into permission.
        return {'target_verified': False,
                'boot_id': self.evidence._boot(),
                'reason': 'host_identity_and_authorization_not_attested'}

    def observe_original_owner(self, device, boot):
        if device != self.device_path:
            raise ValueError('device_path_mismatch')
        report = self.evidence.discover_original_owner(device)
        return {'identity_valid': False, 'original_owner': None,
                'upstream': [], 'report': report}

    def verify_global_fd_clear(self, device, boot):
        if device != self.device_path:
            raise ValueError('device_path_mismatch')
        report = self.evidence.observe_device(device)
        return {'scan_complete': False,
                'owners': report['fd_audit'].get('owners', []),
                'observation_is_atomic': False,
                'report': report}

    @staticmethod
    def _blocked(*args, **kwargs):
        raise RuntimeError('HOLD: privileged_host_ops_not_implemented')

    quiesce_original_and_upstream = _blocked
    launch_external_parked = _blocked
    verify_parked_instance = _blocked
    open_owner_once = _blocked
    observe_external_owner = _blocked
    read_position_once = _blocked
    close_owner_and_verify = _blocked


__all__ = ['ReadOnlyHostOps']
