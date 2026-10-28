#!/usr/bin/env python3
"""Execute a recorded absolute-pose sequence and record one frame per step.

The operator hand-tuned the sequence ``动作序列_微调到能抓.md`` (a list of
``ros2 topic pub`` blocks).  This script replays it in order, moving to each
absolute pose in bounded chunks, and after every chunk writes:

  * ``steps.jsonl`` — full pose, block features (u, v, y_top, w, s), status
  * ``NNN_<tag>.png`` — the wrist frame at that moment

Output goes under ``data/抓取红木块序列集合/<位置>/复现_<时间戳>/``.

ID1 (gripper) is only ever commanded as an absolute target inside
[250, 545]; everything else goes through the resident step server's guards.
"""
from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from step_client import StepChannel  # noqa: E402

PAIR = re.compile(r'id:\s*(\d+),\s*position:\s*(\d+)')
WS = HERE.parents[1]
ID1_RANGE = (250, 545)
ENVELOPE = {'2': (140, 880), '3': (80, 250), '4': (740, 920), '5': (380, 650), '6': (300, 700)}


def parse_poses(path):
    poses = []
    for block in Path(path).read_text(encoding='utf-8').split('```bash')[1:]:
        pairs = PAIR.findall(block.split('```')[0])
        if len(pairs) == 6:
            poses.append({int(sid): int(pos) for sid, pos in pairs})
    return poses


def pull(remote, local):
    sys.path.insert(0, '/ws/docs/真机/tmp/commands')
    import command_config as cfg
    subprocess.run(['sshpass', '-p', cfg.ARM_SSH_PASSWORD, 'ssh',
                    '-o', 'StrictHostKeyChecking=no', cfg.ROBOT_SSH_TARGET,
                    f'docker cp ArmPiUltra:{remote} {remote}'],
                   capture_output=True, timeout=45)
    subprocess.run(['sshpass', '-p', cfg.ARM_SSH_PASSWORD, 'scp',
                    '-o', 'StrictHostKeyChecking=no', f'{cfg.ROBOT_SSH_TARGET}:{remote}', str(local)],
                   capture_output=True, timeout=90)


def record(channel, out_dir, rows, tag):
    features = channel.call({'cmd': 'features'})
    axes = channel.call({'cmd': 'state'})['axes']
    channel.call({'cmd': 'save_frame', 'path': '/tmp/hil_live.png'})
    image = out_dir / f'{len(rows):03d}_{tag}.png'
    try:
        pull('/tmp/hil_live.png', image)
    except Exception:
        image = None
    row = {'ts': time.strftime('%H:%M:%S'), 'tag': tag, 'axes': axes,
           'u': features.get('u'), 'v': features.get('v'), 'y_top': features.get('y_top'),
           'w': features.get('w'), 's': features.get('s'),
           'du': features.get('du'), 'dv': features.get('dv'),
           'status': features.get('status'),
           'image': None if image is None else image.name}
    rows.append(row)
    with (out_dir / 'steps.jsonl').open('a') as handle:
        handle.write(json.dumps(row, ensure_ascii=False) + '\n')
    print(json.dumps({k: row[k] for k in ('tag', 'axes', 'u', 'v', 'y_top', 'w')},
                     ensure_ascii=False), flush=True)
    return row


def move_to(channel, pose, tolerance=3, chunk=20):
    """Drive to an absolute pose. Returns the last reply status."""
    last = 'ALREADY_THERE'
    for _ in range(12):
        axes = channel.call({'cmd': 'state'})['axes']
        deltas = {str(sid): int(pose[sid]) - int(axes[str(sid)]) for sid in pose
                  if abs(int(pose[sid]) - int(axes[str(sid)])) > tolerance}
        if not deltas:
            return last
        if '1' in deltas:
            want = max(ID1_RANGE[0], min(ID1_RANGE[1], int(pose[1])))
            reply = channel.call({'cmd': 'open', 'to': want, 'tolerance': 16})
            last = reply['status']
            deltas.pop('1')
            if not deltas:
                return last
            axes = reply.get('after') or channel.call({'cmd': 'state'})['axes']
        chunked = {}
        for sid, value in deltas.items():
            low, high = ENVELOPE[sid]
            target = int(axes[sid]) + max(-chunk, min(chunk, value))
            if not low <= target <= high:
                print(f'  REFUSED axis {sid} target {target} outside {low}..{high}', flush=True)
                return 'REFUSED'
            chunked[sid] = max(-chunk, min(chunk, value))
        reply = channel.call({'cmd': 'apply', 'deltas': chunked})
        last = reply['status']
        after = reply.get('after') or channel.call({'cmd': 'state'})['axes']
        print(f'  move {chunked} -> {reply["status"]} {after}', flush=True)
        if reply['status'] not in ('MOVED',):
            # 死区吃掉的小步长：连续同样请求不产生位移时退出
            realised = {s: after[s] - int(axes[s]) for s in chunked}
            if all(v == 0 for v in realised.values()):
                return 'DEADBAND'
    return last


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--sequence',
                        default=str(HERE.parent / 'data/抓取红木块序列集合/位置1/动作序列_微调到能抓.md'))
    parser.add_argument('--out-root', default=str(HERE.parent / 'data/抓取红木块序列集合/位置1'))
    parser.add_argument('--chunk', type=int, default=20)
    args = parser.parse_args(argv)

    poses = parse_poses(args.sequence)
    stamp = time.strftime('%Y%m%d_%H%M%S')
    out_dir = Path(args.out_root) / f'复现_{stamp}'
    out_dir.mkdir(parents=True, exist_ok=True)
    print(f'{len(poses)} poses -> {out_dir}')
    rows = []
    with StepChannel() as channel:
        record(channel, out_dir, rows, 'initial')
        for index, pose in enumerate(poses):
            print(f'pose {index}: {pose}', flush=True)
            status = move_to(channel, pose, chunk=args.chunk)
            print(f'  status={status}', flush=True)
            record(channel, out_dir, rows, f'pose{index}')
    print(f'done: {len(rows)} records in {out_dir}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
