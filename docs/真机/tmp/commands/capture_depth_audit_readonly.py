#!/usr/bin/env python3
"""Collect existing synchronized depth diagnostics without motion or parameter edits."""
import argparse
import base64
from datetime import datetime
import io
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import tarfile

from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--label', required=True)
    parser.add_argument('--frames', type=int, default=8)
    args = parser.parse_args()
    if not re.fullmatch(r'[A-Za-z0-9_-]+', args.label):
        parser.error('label must contain only letters, digits, underscore or hyphen')
    if not 1 <= args.frames <= 30:
        parser.error('frames must be in 1..30')
    commands = Path(__file__).resolve().parent
    name = f'{args.label}_{datetime.now():%Y%m%d_%H%M%S}'
    output = commands.parent / 'data' / name
    output.mkdir(exist_ok=False)
    remote_dir = '/tmp/' + name
    setup = [
        'set -e', 'export ROS_DOMAIN_ID=100',
        'source /opt/ros/humble/setup.zsh',
        'source /home/ubuntu/ros2_ws/install/setup.zsh',
        'mkdir -p ' + shlex.quote(remote_dir),
    ]
    for filename in ('diagnose_depth_height_unconstrained.py',
                     'sample_online_red_object_pose.py'):
        payload = base64.b64encode((commands / filename).read_bytes()).decode()
        setup.append('printf %s ' + shlex.quote(payload) + ' | base64 -d > '
                     + shlex.quote(remote_dir + '/' + filename))
    setup.extend([
        'cd ' + shlex.quote(remote_dir),
        f'python3 diagnose_depth_height_unconstrained.py --frames {args.frames} '
        '--timeout 45 --output-dir report_dir',
    ])
    env = dict(os.environ, SSHPASS=ARM_SSH_PASSWORD)
    ssh = ['sshpass', '-e', 'ssh', '-T', '-o', 'StrictHostKeyChecking=no',
           '-o', 'ConnectTimeout=10', ROBOT_SSH_TARGET]

    def remote(script, timeout):
        return subprocess.run(
            ssh + ['docker exec -i -u ubuntu ArmPiUltra /bin/zsh -lc '
                   + shlex.quote(script)], env=env, capture_output=True,
            timeout=timeout, check=True)

    try:
        capture = remote('\n'.join(setup), 90)
    except subprocess.CalledProcessError as exc:
        (output / 'capture.log').write_bytes(exc.stdout + exc.stderr)
        raise SystemExit(f'Capture failed; inspect {output / "capture.log"}')
    (output / 'capture.log').write_bytes(capture.stdout + capture.stderr)
    archive = remote('tar czf - -C ' + shlex.quote(remote_dir) + ' report_dir', 30)
    with tarfile.open(fileobj=io.BytesIO(archive.stdout), mode='r:gz') as bundle:
        # Reject links and paths escaping the local result directory.
        for member in bundle.getmembers():
            target = (output / member.name).resolve()
            if not target.is_relative_to(output.resolve()) or not (
                    member.isfile() or member.isdir()):
                raise ValueError('unexpected archive member')
        bundle.extractall(output)
    report = json.loads((output / 'report_dir/report.json').read_text())
    rows = report['samples']
    summary = {
        'report': str(output / 'report_dir/report.json'),
        'label_is_operator_metadata_not_orientation_measurement': args.label,
        'frames': len(rows), 'errors': report['errors'],
        'home': report['stable_at_required_home'],
        'rgb_centers_px': [row['rgb_center_px'] for row in rows],
        'red_depth_fraction': [row['red_depth_fraction'] for row in rows],
        'red_surface_points_above_support_5mm': [
            row['red_above_5mm_points'] for row in rows],
        'object_height_estimation_run': False,
        'servo_command_sent': False, 'camera_parameter_changed': False,
    }
    (output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
