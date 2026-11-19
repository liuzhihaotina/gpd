"""Offline readiness audit for production static-owner authorization.

Reads only local source/metadata. Does not load command_config env values,
connect SSH, inspect remote processes, signal anything, open devices, or run a
backend. A passing local audit is necessary, never sufficient, for real use.
"""
import hashlib
from pathlib import Path

from arm_visual_servo_external.authorization.authorization_gate import StaticAuthorizationPacket, validate_packet


ROOT = Path(__file__).resolve().parent
SDK_PATH = Path('/ws/docs/真机/tmp/data/servo_driver_candidate_v4/candidate/ros_robot_controller/ros_robot_controller_sdk.py')
SDK_SHA256 = '796a0e1be543a1cc81b580db4526aad8c78c641ab24fd3220f5848bdf580141f'
CONFIG_PATH = Path('/ws/docs/真机/tmp/commands/command_config.py')

# No real adapter is allowed to be silently inferred from an old deployment
# script. This name is an explicit future implementation marker.
REQUIRED_REAL_ADAPTER = 'production_remote_backend.py'


def sha256(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def audit_local_readiness(packet, *, real_adapter_path=None):
    reasons = []
    packet_result = validate_packet(packet)
    if packet_result['status'] != 'READY_FOR_EXPLICIT_AUTHORIZATION':
        reasons.extend('packet:' + reason for reason in packet_result['reasons'])
    if not CONFIG_PATH.is_file():
        reasons.append('command_config_missing')
    if not SDK_PATH.is_file():
        reasons.append('pinned_sdk_missing')
    else:
        try:
            if sha256(SDK_PATH) != SDK_SHA256:
                reasons.append('pinned_sdk_hash_mismatch')
        except OSError as exc:
            reasons.append('pinned_sdk_unreadable:' + type(exc).__name__)
    if real_adapter_path is None:
        reasons.append('production_remote_adapter_not_implemented')
    else:
        path = Path(real_adapter_path)
        if path.name != REQUIRED_REAL_ADAPTER:
            reasons.append('real_adapter_filename_invalid')
        if not path.is_file():
            reasons.append('real_adapter_missing')
        else:
            reasons.append('real_adapter_provider_not_bound')
    return {
        'schema': 'external-owner-local-readiness-v1',
        'status': 'BLOCKED' if reasons else 'READY_FOR_EXPLICIT_AUTHORIZATION',
        'reasons': sorted(set(reasons)),
        'execution_allowed': False,
        'hardware_io_allowed': False,
        'motion_authorized': False,
        'remote_contacted': False,
        'physical_serial_opened': False,
        'credentials_loaded': False,
        'packet': packet_result,
        'required_real_adapter': REQUIRED_REAL_ADAPTER,
        'scope': 'static_read_only_ID6_to_ID1_once_no_retry',
    }


__all__ = ['audit_local_readiness', 'CONFIG_PATH', 'ROOT', 'SDK_PATH',
           'SDK_SHA256']
