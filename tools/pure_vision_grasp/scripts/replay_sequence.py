#!/usr/bin/env python3
"""Replay a hand-tuned absolute-pose sequence, recording observations.

The operator records the commands that worked (``动作序列_微调到能抓.md``, a list of
``ros2 topic pub`` blocks with absolute ``{id, position}`` pairs).  Replaying those
pulses blindly would reproduce the motion but record nothing learnable, so this
runner splits every jump into <=``chunk`` pulse steps, measures the wrist features
after each step, and writes one record per step.

Differences from ``hil_cmd.py play``: absolute poses instead of deltas, automatic
chunking of large jumps, and ID1 included so the closing move can be replayed.

Guards are the same as the supervised CLI: pose envelope, near-field ID4 cap,
stall detection with a sticky lock.
"""
from __future__ import annotations

import argparse
import json
import re
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from step_client import StepChannel  # noqa: E402
from hil_cmd import (DATA, IMAGE, LOCK, check_envelope, pull_image,  # noqa: E402
                     STALL_FRACTION)

PAIR = re.compile(r'id:\s*(\d+),\s*position:\s*(\d+)')


def parse_sequence(path):
    """Return the list of absolute poses in file order."""
    text = Path(path).read_text(encoding='utf-8')
    poses = []
    for block in text.split('```bash')[1:]:
        body = block.split('```')[0]
        pairs = PAIR.findall(body)
        if len(pairs) == 6:
            poses.append({int(sid): int(pos) for sid, pos in pairs})
    return poses


def snapshot(channel, tag, out_dir, rows):
    features = channel.call({'cmd': 'features'})
    axes = channel.call({'cmd': 'state'})['axes']
    channel.call({'cmd': 'save_frame', 'path': '/tmp/hil_live.png'})
    local = Path(pull_image()) if out_dir else None
    if local and local.exists() and local.stat().st_size > 0:
        target = out_dir / f'{len(rows):02d}_{tag}.png'
        target.write_bytes(local.read_bytes())
    row = {'ts': time.strftime('%H:%M:%S'), 'tag': tag, 'axes': axes,
           'u': features.get('u'), 'v': features.get('v'), 'y_top': features.get('y_top'),
           'w': features.get('w'), 's': features.get('s'),
           'du': features.get('du'), 'dv': features.get('dv'),
           'status': features.get('status')}
    rows.append(row)
    print('  ' + json.dumps({k: row[k] for k in ('tag', 'axes', 'u', 'v', 'y_top', 'w')},
                            ensure_ascii=False), flush=True)
    return row


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('sequence_file')
    parser.add_argument('--chunk', type=int, default=20)
    parser.add_argument('--tolerance', type=int, default=3)
    parser.add_argument('--close-at-end', action='store_true',
                        help='after the last pose, run the close probe and report contact')
    parser.add_argument('--lift-after-close', type=int, default=0)
    parser.add_argument('--out', default='data/grasp_sequence_replay_20261028')
    args = parser.parse_args(argv)

    poses = parse_sequence(args.sequence_file)
    if not poses:
        print('no absolute-pose blocks found')
        return 2
    out_dir = HERE.parent / args.out / time.strftime('%Y%m%d_%H%M%S')
    out_dir.mkdir(parents=True, exist_ok=True)
    rows = []
    print(f'{len(poses)} poses from {args.sequence_file} -> {out_dir}')

    with StepChannel() as channel:
        snapshot(channel, 'initial', out_dir, rows)
        last_w = rows[0]['w'] or 0
        for index, pose in enumerate(poses):
            print(f'pose {index}: {pose}', flush=True)
            idle = 0
            for _ in range(40):
                axes = channel.call({'cmd': 'state'})['axes']
                deltas = {str(sid): int(pose[sid] - int(axes[str(sid)])) for sid in pose
                          if abs(pose[sid] - int(axes[str(sid)])) > args.tolerance}
                if not deltas:
                    break
                chunked = {}
                for sid, value in deltas.items():
                    if sid == '1':
                        continue          # ID1 only ever moves as an absolute target
                    limit = args.chunk
                    if sid == '4' and last_w > 170:
                        limit = min(limit, 6)
                    chunked[sid] = max(-limit, min(limit, value))
                if '1' in deltas:
                    want = int(axes['1']) + max(-60, min(60, deltas['1']))
                    want = max(250, min(545, want))
                    reply = channel.call({'cmd': 'open', 'to': want, 'tolerance': 16})
                    rows.append({'ts': time.strftime('%H:%M:%S'), 'tag': f'pose{index}_id1',
                                 'requested': {'1': want}, 'status': reply['status'],
                                 'axes': reply['after']})
                    print('  ' + json.dumps(rows[-1], ensure_ascii=False), flush=True)
                if not chunked:
                    if '1' not in deltas:
                        break
                    continue
                targets = {sid: int(axes[sid]) + value for sid, value in chunked.items()}
                problem = check_envelope(targets)
                if problem:
                    print(f'  REFUSED {problem} targets={targets}')
                    break
                reply = channel.call({'cmd': 'apply', 'deltas': chunked})
                realised = {sid: reply['after'][sid] - int(axes[sid]) for sid in chunked}
                stalled = [sid for sid, value in chunked.items()
                           if abs(value) >= 10 and abs(realised[sid]) < abs(value) * STALL_FRACTION]
                row = {'ts': time.strftime('%H:%M:%S'), 'tag': f'pose{index}',
                       'requested': chunked, 'realised': realised,
                       'axes': reply['after'], 'status': reply['status']}
                rows.append(row)
                print('  ' + json.dumps(row, ensure_ascii=False), flush=True)
                if stalled:
                    LOCK.write_text(f'stall in replay pose {index} axes {stalled}')
                    print(f'  STALL {stalled} -> locked')
                    break
                if all(value == 0 for value in realised.values()):
                    idle += 1
                    if idle >= 3:
                        print('  deadband: three attempts with zero motion, moving on')
                        break
                else:
                    idle = 0
            final = snapshot(channel, f'pose{index}_end', out_dir, rows)
            last_w = final.get('w') or last_w

        contact = None
        if args.close_at_end:
            reply = channel.call({'cmd': 'grab', 'open_to': 280, 'close_to': 540,
                                  'step': 45, 'contact_advance': 10}, timeout_s=240)
            contact = reply.get('contact')
            print('close probe:', reply['status'], 'contact=', contact,
                  'stall_id1=', reply.get('stall_id1'))
            for trail in reply.get('trail', []):
                print('   ', trail)
            rows.append({'ts': time.strftime('%H:%M:%S'), 'tag': 'close',
                         'status': reply['status'], 'contact': contact,
                         'stall_id1': reply.get('stall_id1'), 'trail': reply.get('trail')})
            if args.lift_after_close and contact:
                channel.call({'cmd': 'apply', 'deltas': {'3': args.lift_after_close}})
                snapshot(channel, 'after_lift', out_dir, rows)

    (out_dir / 'replay.jsonl').write_text(
        '\n'.join(json.dumps(row, ensure_ascii=False) for row in rows) + '\n')
    print(f'wrote {out_dir}/replay.jsonl  ({len(rows)} rows)')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
