"""Build an offline, hash-pinned manifest for a future static Owner review.

No import of command_config/serial/ROS, deployment, SSH, process operation, or
serial open. The manifest is an inventory, never an execution permit.
"""
import hashlib
from pathlib import Path

PACKAGE = Path(__file__).resolve().parents[1]
SDK = Path('/ws/docs/真机/tmp/data/servo_driver_candidate_v4/candidate/ros_robot_controller/ros_robot_controller_sdk.py')
SDK_SHA256 = '796a0e1be543a1cc81b580db4526aad8c78c641ab24fd3220f5848bdf580141f'

# Explicit allowlist. Fake/ROS/simulation tools can never enter a candidate
# deployment bundle merely because another file is added to the repository.
SOURCE_FILES = (
    '__init__.py',
    'protocol/__init__.py',
    'protocol/bounded_servo_readonly.py',
    'protocol/sdk_overlay.py',
    'protocol/static_owner.py',
    'protocol/static_read_acceptance.py',
    'runtime/__init__.py',
    'runtime/process_identity.py',
    'runtime/fd_ownership.py',
    'runtime/owner_lock.py',
    'runtime/session_ledger.py',
    'runtime/journal.py',
    'runtime/handover_preflight.py',
    'remote/__init__.py',
    'remote/remote_control_helper.py',
    'remote/remote_owner_process.py',
    'remote/owner_socket_rpc.py',
    'remote/remote_owner_rpc.py',
    'remote/host_observation.py',
    'remote/pidfd_instance.py',
    'remote/host_observation_lease.py',
    'remote/host_ops_readonly.py',
)


def _digest(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def build_manifest(*, package=PACKAGE, sdk=SDK):
    package, sdk = Path(package), Path(sdk)
    if not package.is_dir() or package.is_symlink():
        raise ValueError('package_directory_missing_or_symlink')
    rows = []
    for name in SOURCE_FILES:
        path = package / name
        if path.is_symlink() or not path.is_file():
            raise ValueError('source_missing_or_symlink:' + name)
        rows.append({'relative_path': name, 'sha256': _digest(path),
                     'bytes': path.stat().st_size})
    if sdk.is_symlink() or not sdk.is_file():
        raise ValueError('archived_sdk_missing_or_symlink')
    digest = _digest(sdk)
    if digest != SDK_SHA256:
        raise ValueError('archived_sdk_hash_mismatch')
    return {'schema': 'aurora-static-owner-source-inventory-v1',
            'scope': 'offline_manifest_only',
            'source_files': rows,
            'sdk': {'sha256': digest, 'bytes': sdk.stat().st_size,
                    'purpose': 'archived_source_hash_check_only'},
            'fake_tools_included': False,
            'credentials_included': False,
            'robot_contacted': False,
            'ssh_connected': False,
            'device_opened': False,
            'production_owner_open_enabled': False,
            'host_ops_quiesce_enabled': False,
            'deployment_allowed': False,
            'hardware_io_allowed': False,
            'motion_authorized': False}


__all__ = ['PACKAGE', 'SDK', 'SDK_SHA256', 'SOURCE_FILES', 'build_manifest']
