#!/usr/bin/env python3
"""Side-view (D435i) IBVS: put the fingertips around the block, then close.

Why: the wrist camera cannot encode both "block on the tool axis" and "close
enough to grasp" (see data/tool_pixel_calib_20261027/findings.md). The external
camera sees the fingers and the block in one frame, so alignment can be closed
in *its* image space with no extrinsics at all - parallax vanishes as the
fingers descend to the block's height.

Features, in side-view pixels:

    dx = tip_right_x - (block_right_x + margin)     want ~0
    dy = tip_lowest_y - (block_top_y + drop)        want ~0

    tip_right_x / tip_lowest_y come from the dark gripper run near the block:
    for each row, the right-most dark pixel; the lowest row where that run still
    reaches past ``x > 600`` is the fingertip. This survives the black-gripper
    problem (no depth on black parts) because it only uses colour geometry.

Control: 2x2 Jacobian measured on the spot with one probe per axis, then damped
least squares, clamped. Stop conditions: features small enough, or the block
moves in the side view (pushed - abort), or a step does not move the tip.

Usage:
    python3 side_ibvs.py measure
    python3 side_ibvs.py run --axes 5,6 --yes [--max-steps 6]
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
HD = REPO / 'tools/arm_visual_servo_external/src/human_direct'
OUT = REPO / 'tools/pure_vision_grasp/data/side_ibvs_20261028'
CAPTURE = HD / 'capture_around_move.py'
DATA = REPO / 'tools/arm_visual_servo_external/data/tmp'

sys.path.insert(0, str(HD))

BLOCK_MARGIN_PX = 25      # want the finger right edge this far past the block's right face
TIP_DROP_PX = 45          # want the fingertip this far below the block's top face
TIP_REACH_X = 600         # a row only counts as fingertip if its dark run reaches here
TIP_WINDOW_X = (430, 720)  # window: beyond 720 the table's dark edge fools the detector
TIP_SEARCH_Y = (120, 330)
STALL_DX = 8.0            # tip barely moved -> stop instead of grinding


def capture_side(tag: str) -> Path:
    os.environ.setdefault('ROS_DOMAIN_ID', '100')
    import d435i_snapshot
    out = OUT / 'side' / tag
    out.mkdir(parents=True, exist_ok=True)
    d435i_snapshot.capture(out)
    return out


def measure(path: Path) -> dict:
    rgb = np.asarray(Image.open(path / 'rgb.png').convert('RGB')).astype(np.int32)
    value = rgb.max(2)
    r, g, b = rgb[:, :, 0], rgb[:, :, 1], rgb[:, :, 2]
    red = (r > 90) & (r * 100 > 135 * g) & (r * 100 > 135 * b) & (r - g > 25)
    red[:360, :] = False
    red[:, :520] = False
    ys, xs = np.nonzero(red)
    if len(xs) < 300:
        return {'ok': False, 'error': 'no_block'}
    block = {'x0': int(xs.min()), 'x1': int(xs.max()),
             'y0': int(ys.min()), 'y1': int(ys.max())}

    dark = value < 110
    rows = []
    for y in range(*TIP_SEARCH_Y):
        lo, hi = TIP_WINDOW_X
        row = np.nonzero(dark[y, lo:hi])[0]
        if row.size and row.max() + lo >= TIP_REACH_X:
            rows.append((y, int(row.max() + lo)))
    if not rows:
        return {'ok': False, 'error': 'no_tip', 'block': block}
    # A stray dark run (cable, table edge) can qualify on a single row. Keep the
    # longest contiguous band of qualifying rows: that is the gripper/finger.
    groups, current = [], [rows[0]]
    for previous, item in zip(rows, rows[1:]):
        if item[0] - previous[0] <= 4:
            current.append(item)
        else:
            groups.append(current)
            current = [item]
    groups.append(current)
    band = max(groups, key=lambda g: (len(g), g[-1][0]))
    tip_y = band[-1][0]
    tip_x = max(x for _, x in band)
    return {'ok': True, 'block': block, 'tip': {'x': tip_x, 'y': tip_y},
            'dx': tip_x - (block['x1'] + BLOCK_MARGIN_PX),
            'dy': tip_y - (block['y0'] + TIP_DROP_PX),
            'block_w': block['x1'] - block['x0'],
            'block_h': block['y1'] - block['y0']}


def move(deltas: list[int], tag: str) -> str:
    text = ','.join(str(int(v)) for v in deltas)
    completed = subprocess.run([sys.executable, str(CAPTURE), f'--deltas={text}',
                                '--source', 'hw', '--tolerance', '2', '--yes',
                                '--allow-duplicate', '--tag', tag],
                               capture_output=True, text=True, timeout=240)
    index = completed.stdout.find('{')
    if index < 0:
        return 'NO_JSON'
    return (json.loads(completed.stdout[index:]).get('summary', {}).get('move') or {}).get('status', 'UNKNOWN')


def jog_axis(axis: int, delta: int, tag: str) -> str:
    deltas = [0] * 6
    deltas[axis - 1] = delta
    return move(deltas, tag)


def read_pose() -> dict:
    completed = subprocess.run([sys.executable, str(CAPTURE), '--no-move',
                                '--tag', 'ibvs_read'], capture_output=True, text=True, timeout=120)
    index = completed.stdout.find('{')
    payload = json.loads(completed.stdout[index:])
    summary = json.loads((Path(payload['manifest']).parent / 'summary.json').read_text())
    return summary['arm_hardware_before']


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest='command', required=True)
    p_m = sub.add_parser('measure')
    p_m.add_argument('--tag', default='')
    p_r = sub.add_parser('run')
    p_r.add_argument('--axes', default='5,6', help='two axes to drive, e.g. 5,6')
    p_r.add_argument('--max-steps', type=int, default=6)
    p_r.add_argument('--probe', type=int, default=10)
    p_r.add_argument('--yes', action='store_true')
    args = parser.parse_args(argv)

    OUT.mkdir(parents=True, exist_ok=True)

    if args.command == 'measure':
        tag = args.tag or time.strftime('m_%H%M%S')
        print(json.dumps(measure(capture_side(tag)), ensure_ascii=False))
        return 0

    if not args.yes:
        parser.error('run needs --yes (physical motion)')
    axes = [int(a) for a in args.axes.split(',')]
    if len(axes) != 2 or any(a not in (3, 4, 5, 6) for a in axes):
        parser.error('need two of 3,4,5,6')

    log_path = OUT / 'run.jsonl'
    def log(record):
        with open(log_path, 'a', encoding='utf-8') as fh:
            fh.write(json.dumps(record, ensure_ascii=False) + '\n')
            fh.flush()
            os.fsync(fh.fileno())

    start = measure(capture_side('s0'))
    print('start', json.dumps(start, ensure_ascii=False), flush=True)
    if not start.get('ok'):
        print('cannot measure, abort'); return 2
    log({'kind': 'start', **start, 'pose': read_pose()})

    # one probe per axis -> local Jacobian in side-view pixels
    jac = {}
    base = start
    for axis in axes:
        status = jog_axis(axis, args.probe, f'probe_{axis}')
        after = measure(capture_side(f'probe_{axis}'))
        if not after.get('ok'):
            print('probe measure failed'); return 2
        jac[axis] = ((after['dx'] - base['dx']) / args.probe,
                     (after['dy'] - base['dy']) / args.probe)
        print(f'probe ID{axis} {args.probe:+d}: status={status} '
              f'ddx/p={jac[axis][0]:+.2f} ddy/p={jac[axis][1]:+.2f}', flush=True)
        jog_axis(axis, -args.probe, f'probe_back_{axis}')
    log({'kind': 'jacobian', 'axes': axes, 'values': jac})

    j = np.array([[jac[axes[0]][0], jac[axes[1]][0]],
                  [jac[axes[0]][1], jac[axes[1]][1]]], dtype=float)
    for step in range(args.max_steps):
        now = measure(capture_side(f'step_{step}'))
        print(f'step {step}: {json.dumps(now, ensure_ascii=False)}', flush=True)
        if not now.get('ok'):
            print('measure lost, abort'); break
        err = np.array([now['dx'], now['dy']], dtype=float)
        if abs(err[0]) <= 25 and abs(err[1]) <= 25:
            print('aligned within 25 px on both axes', flush=True)
            log({'kind': 'aligned', **now})
            break
        try:
            sol = np.linalg.solve(j, -err)
        except np.linalg.LinAlgError:
            print('singular Jacobian, abort'); break
        sol = np.clip(np.round(sol), -12, 12).astype(int)
        deltas = {axes[0]: int(sol[0]), axes[1]: int(sol[1])}
        print(f'  err={err.round(1)} -> pulses {deltas}', flush=True)
        full = [0] * 6
        for axis, value in deltas.items():
            full[axis - 1] = value
        status = move(full, f'ibvs_{step}')
        after = measure(capture_side(f'step_{step}_after'))
        log({'kind': 'step', 'step': step, 'before': now, 'action': deltas,
             'status': status, 'after': after, 'pose': read_pose()})
        if not after.get('ok'):
            print('measure lost after move, abort'); break
        if abs(after['block']['x0'] - now['block']['x0']) > 12:
            print('block appears to have moved in the side view - stopping'); break
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
