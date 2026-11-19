#!/usr/bin/env python3
"""Read-only exact SDK IK check for generated candidates.

Runs the robot's existing aarch64 kinematics package inside its container, but
only calls pure `get_ik`/`angle2pulse`. Candidate `*_endpoint_xyz` fields are
used when present; otherwise centers are used as a fallback. It never imports ROS nodes, calls
`/kinematics/set_pose_target`, publishes `/servo_controller`, or moves the arm.
"""
from __future__ import annotations

import argparse
import base64
import json
import os
import shlex
import subprocess
import sys
from pathlib import Path

COMMANDS_DIR = Path('/ws/docs/真机/tmp/commands')
if str(COMMANDS_DIR) not in sys.path:
    sys.path.insert(0, str(COMMANDS_DIR))

REMOTE_PY = r'''
import json, os, sys
os.environ['CHASSIS_TYPE'] = 'None'
MIN_MARGIN = float(os.environ.get('IK_MIN_JOINT_MARGIN_PULSE', '0'))
import kinematics
import kinematics.transform as transform
from kinematics.inverse_kinematics import get_ik, get_link, get_joint_range

data = json.loads(open(sys.argv[1], encoding='utf-8').read())
rows = data.get('accepted') or data.get('candidates') or []
out = []
for row in rows:
    if row.get('accepted') is False:
        continue
    pitch = float(row['pitch_deg'])
    stages = {}
    accepted = True
    for stage, endpoint_key, center_key in (
            ('grasp', 'grasp_endpoint_xyz', 'grasp_center_xyz'),
            ('pregrasp', 'pregrasp_endpoint_xyz', 'pregrasp_center_xyz')):
        pos = [float(v) for v in (row.get(endpoint_key) or row[center_key])]
        res = get_ik(pos, pitch, [pitch, pitch]) or []
        solutions = []
        for sol in res:
            pulses = transform.angle2pulse(sol[0])
            flat = pulses[0] if pulses and isinstance(pulses[0], (list, tuple)) else pulses
            pulse = [float(v) for v in flat]
            rpy = [float(v) for v in sol[1]]
            margin = min(min(v, 1000.0 - v) for v in pulse) if len(pulse) == 5 else 0.0
            strict = (len(pulse) == 5 and len(rpy) >= 2
                      and abs(rpy[1] - pitch) <= 0.2
                      and all(0.0 <= v <= 1000.0 for v in pulse)
                      and margin >= MIN_MARGIN)
            solutions.append({
                'pulse_id6_to_id2': [round(v, 3) for v in pulse],
                'rpy_deg': [round(v, 4) for v in rpy],
                'strict_ok': strict,
                'joint_margin_pulse': round(margin, 3),
            })
        solutions.sort(key=lambda s: (s['strict_ok'], s['joint_margin_pulse']), reverse=True)
        best = solutions[0] if solutions else None
        ok = bool(best and best['strict_ok'])
        stages[stage] = {
            'position': pos,
            'solution_count': len(solutions),
            'best': best,
            'strict_ok': ok,
            'rejection_reason': None if ok else (
                'no_solution' if not solutions else
                'joint_margin_below_min' if best and best['joint_margin_pulse'] < MIN_MARGIN else
                'no_strict_solution'),
        }
        accepted = accepted and ok
    out.append({
        'id': row.get('id'),
        'pitch_deg': pitch,
        'yaw_deg': row.get('yaw_deg'),
        'width_m': row.get('width_m'),
        'stages': stages,
        'ik_status': 'STRICT_IK_OK' if accepted else 'STRICT_IK_REJECTED',
        'tool_offset_applied': bool(row.get('tool_offset_applied')),
    })
print(json.dumps({
    'schema': 'sdk-ik-check-v1',
    'package': kinematics.__file__,
    'link_lengths_m': get_link(),
    'joint_ranges_deg': get_joint_range('deg'),
    'candidate_count': len(out),
    'accepted_count': sum(1 for r in out if r['ik_status'] == 'STRICT_IK_OK'),
    'results': out,
    'robot_contacted': True,
    'motion_sent': False,
    'servo_publish': False,
    'min_joint_margin_pulse': MIN_MARGIN,
    'note': 'pure SDK get_ik only; uses grasp_endpoint_xyz when supplied, else center',
}, ensure_ascii=False, indent=2))
'''


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--input', type=Path, required=True,
                    help='candidate JSON from grasp_candidates.py')
    ap.add_argument('--output', type=Path, required=True)
    ap.add_argument('--timeout', type=float, default=60.0)
    ap.add_argument('--min-joint-margin-pulse', type=float, default=80.0,
                    help='reject a solver solution if any joint is closer than this to 0/1000')
    args = ap.parse_args()
    remote_py = base64.b64encode(REMOTE_PY.encode('utf-8')).decode('ascii')
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
    remote_cmd = (
        "docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
        + shlex.quote(
            "export ROS_DOMAIN_ID=100; export CHASSIS_TYPE=None; "
            "source /opt/ros/humble/setup.zsh; "
            "source /home/ubuntu/ros2_ws/install/setup.zsh; "
            f"export IK_MIN_JOINT_MARGIN_PULSE={args.min_joint_margin_pulse}; "
            "export PYTHONPATH=/home/ubuntu/ros2_ws/install/kinematics/lib/python3.10/site-packages:$PYTHONPATH; "
            f"printf %s {remote_py} | base64 -d > /tmp/ik_check_remote.py; "
            "cat > /tmp/ik_check_input.json; "
            "python3 /tmp/ik_check_remote.py /tmp/ik_check_input.json"
        )
    )
    env = os.environ.copy()
    env['SSHPASS'] = ARM_SSH_PASSWORD
    cmd = ['sshpass', '-e', 'ssh', '-T', '-o', 'StrictHostKeyChecking=no',
           '-o', 'ConnectTimeout=10', ROBOT_SSH_TARGET, remote_cmd]
    try:
        proc = subprocess.run(cmd, input=args.input.read_text(),
                              capture_output=True, text=True,
                              timeout=args.timeout, env=env, check=False)
    except subprocess.TimeoutExpired as exc:
        print(f'IK check timeout: {exc}', file=sys.stderr)
        return 124
    if proc.returncode != 0:
        print(proc.stdout[-2000:], file=sys.stderr)
        print(proc.stderr[-2000:], file=sys.stderr)
        return proc.returncode or 2
    try:
        report = json.loads(proc.stdout)
    except json.JSONDecodeError:
        print('remote output is not JSON:', file=sys.stderr)
        print(proc.stdout[-3000:], file=sys.stderr)
        return 2
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n',
                           encoding='utf-8')
    print(json.dumps({
        'input': str(args.input),
        'output': str(args.output),
        'candidate_count': report['candidate_count'],
        'accepted_count': report['accepted_count'],
        'motion_sent': False,
        'servo_publish': False,
    }, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
