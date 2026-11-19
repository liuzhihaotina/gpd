"""Offline CLI for visible-/proc original-Owner discovery on a fake regular file.

No SSH, real device path, signal, SDK or serial operation. This cannot prove
host-wide visibility or future exclusivity; result always HOLD. Real-host
observation must use a separately reviewed, explicitly authorized entrypoint.
"""
import argparse
import json
import os
from pathlib import Path
import stat

from arm_visual_servo_external.remote.host_observation import ReadOnlyHostEvidence


def inspect_fake_file(path, *, observer=None):
    path = Path(path).absolute()
    # Never follow a symlink or inspect even an alias under /dev here.
    if path == Path('/dev') or Path('/dev') in path.parents:
        raise ValueError('real_device_paths_forbidden')
    info = path.lstat()
    if (not stat.S_ISREG(info.st_mode) or info.st_uid != os.geteuid()
            or stat.S_ISLNK(info.st_mode)):
        raise ValueError('private_regular_test_file_required')
    evidence = (observer or ReadOnlyHostEvidence()).discover_original_owner(
        path, test_regular_file=True)
    if evidence.get('synthetic') is not True or evidence.get('status') != 'HOLD':
        raise RuntimeError('observer_provenance_or_hold_missing')
    return {'schema': 'aurora-offline-host-preflight-v1',
            'status': 'HOLD', 'fake_path': str(path), 'evidence': evidence,
            'visible_owner_count': len(evidence['first_fd_scan']['fd_audit'].get('owners', ())),
            'process_identity_recorded': evidence['original'] is not None,
            'host_wide_exclusivity_proven': False,
            'static_read_allowed': False, 'quiesce_allowed': False,
            'serial_open_allowed': False, 'motion_authorized': False,
            'ssh_connected': False, 'robot_contacted': False}


def write_report(result, directory):
    root = Path(directory).absolute()
    root.mkdir(mode=0o700, parents=True, exist_ok=False)
    dfd = os.open(root, os.O_RDONLY | os.O_DIRECTORY | os.O_CLOEXEC | os.O_NOFOLLOW)
    try:
        fd = os.open('report.json', os.O_WRONLY | os.O_CREAT | os.O_EXCL |
                     os.O_CLOEXEC | os.O_NOFOLLOW, 0o600, dir_fd=dfd)
        try:
            raw = (json.dumps(result, indent=2, allow_nan=False) + '\n').encode()
            if os.write(fd, raw) != len(raw):
                raise OSError('partial_preflight_report_write')
            os.fsync(fd)
        finally:
            os.close(fd)
        os.fsync(dfd)
    finally:
        os.close(dfd)
    return root / 'report.json'


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fake-regular-file', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args(argv)
    report = inspect_fake_file(args.fake_regular_file)
    result_path = write_report(report, args.output_dir)
    print(json.dumps({'status': 'HOLD', 'report': str(result_path),
                      'fake_only': True, 'serial_open_allowed': False}))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
