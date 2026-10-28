#!/usr/bin/env python3
"""Side-view (D435i) jaw-vs-block alignment check and jog helper.

Why this exists: the wrist camera shares the gripper's own kinematic chain, so it
cannot tell "jaws straddle the block" from "block is at some taught pixel". The
D435i sees both from outside. It has no usable extrinsics, so everything here is
in *pixels of the side view*, and the mapping pixel <-> pulse is measured on the
spot with one jog instead of assumed.

Commands:
    measure                 capture and print the side-view geometry
    jog --deltas ...        move the arm and re-measure (uses capture_around_move)

Nothing here publishes to /servo_controller directly; motion goes through
capture_around_move.py, which holds the lock and reads hardware state.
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
OUT = Path('/ws/tools/arm_visual_servo_external/data/tmp/d435i_align')
CAPTURE = HD / 'capture_around_move.py'

sys.path.insert(0, str(HD))


def capture(tag: str) -> dict:
    os.environ.setdefault('ROS_DOMAIN_ID', '100')
    out = OUT / tag
    out.mkdir(parents=True, exist_ok=True)
    import d435i_snapshot
    d435i_snapshot.capture(out)
    return {'dir': out}


def _red_bbox(rgb: np.ndarray, roi) -> tuple | None:
    x0, x1, y0, y1 = roi
    sub = rgb[y0:y1, x0:x1].astype(np.int32)
    r, g, b = sub[:, :, 0], sub[:, :, 1], sub[:, :, 2]
    mask = (r > 90) & (r * 100 > 135 * g) & (r * 100 > 135 * b) & (r - g > 25)
    ys, xs = np.nonzero(mask)
    if len(xs) < 300:
        return None
    return (int(xs.min() + x0), int(xs.max() + x0), int(ys.min() + y0), int(ys.max() + y0))


def _arm_bbox(rgb: np.ndarray, block: tuple | None) -> tuple | None:
    """Gripper head only: dark pixels in the upper part of the frame.

    The arm base sits lower-left and is dark too, so the head band is cut at
    0.35 H. ``arm_right_edge_x`` is the finger edge closest to the block, which
    is what the jog mapping is measured on.
    """
    value = rgb.max(2)
    dark = value < 95
    h, w = dark.shape
    roi = np.zeros_like(dark)
    roi[int(h * 0.02):int(h * 0.30), int(w * 0.15):int(w * 0.58)] = True
    mask = dark & roi
    ys, xs = np.nonzero(mask)
    if len(xs) < 500:
        return None
    return {'left': int(xs.min()), 'right': int(xs.max()),
            'top': int(ys.min()), 'bottom': int(ys.max()),
            'median_x': int(np.median(xs)), 'median_y': int(np.median(ys)),
            'pixels': int(len(xs))}


def measure(path: Path, label: str = '') -> dict:
    rgb = np.asarray(Image.open(path / 'rgb.png').convert('RGB'))
    depth = np.load(path / 'depth_m.npy')
    meta = json.loads((path / 'metadata.json').read_text())
    h, w = rgb.shape[:2]
    block = _red_bbox(rgb, (int(w * 0.40), int(w * 0.75), int(h * 0.45), int(h * 0.80)))
    arm = _arm_bbox(rgb, block)
    record = {'label': label, 'dir': str(path), 'block_bbox': block, 'arm_tip': arm}
    if block:
        bx = (block[0] + block[1]) // 2
        box_bottom = block[3]
        zs = depth[block[2]:block[3], block[0]:block[1]]
        zs = zs[np.isfinite(zs) & (zs > 0.1)]
        record['block_center_x'] = bx
        record['block_bottom_y'] = box_bottom
        record['block_depth_mm'] = round(float(np.median(zs)) * 1000) if zs.size else None
    if arm and block:
        record['dx_px'] = arm['median_x'] - (block[0] + block[1]) // 2
        record['dx_edge_px'] = arm['right'] - (block[0] + block[1]) // 2
        record['dy_px'] = arm['median_y'] - (block[2] + block[3]) // 2
        if record.get('block_depth_mm'):
            mm_per_px = record['block_depth_mm'] / 1000.0 / meta['camera_info']['fx']
            record['mm_per_px'] = round(mm_per_px * 1000, 3)
            record['dx_mm_approx'] = round(record['dx_px'] * mm_per_px * 1000, 1)
    record['camera'] = {k: meta['camera_info'][k] for k in ('fx', 'fy')}
    return record


def jog(deltas: list[int], tag: str) -> dict:
    text = ','.join(str(int(v)) for v in deltas)
    command = [sys.executable, str(CAPTURE), f'--deltas={text}', '--source', 'hw',
               '--tolerance', '2', '--yes', '--allow-duplicate', '--tag', tag]
    completed = subprocess.run(command, capture_output=True, text=True, timeout=240)
    index = completed.stdout.find('{')
    if index < 0:
        return {'ok': False, 'tail': (completed.stdout + completed.stderr)[-300:]}
    payload = json.loads(completed.stdout[index:])
    summary_path = Path(payload['manifest']).parent / 'summary.json'
    summary = json.loads(summary_path.read_text()) if summary_path.is_file() else {}
    return {'ok': True, 'summary': summary, 'run_dir': payload['manifest'].rsplit('/', 1)[0]}


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest='command', required=True)
    p_measure = sub.add_parser('measure')
    p_measure.add_argument('--tag', default='')
    p_jog = sub.add_parser('jog')
    p_jog.add_argument('--deltas', required=True, help='id1..id6, e.g. 0,0,0,0,0,20')
    p_jog.add_argument('--tag', default='jog')
    args = parser.parse_args(argv)

    if args.command == 'measure':
        tag = args.tag or time.strftime('m_%H%M%S')
        info = capture(tag)
        record = measure(info['dir'], tag)
        print(json.dumps(record, ensure_ascii=False))
        return 0

    deltas = [int(v) for v in args.deltas.split(',')]
    if len(deltas) != 6:
        parser.error('need six deltas')
    print('jogging', deltas)
    result = jog(deltas, args.tag)
    if not result.get('ok'):
        print('jog failed', result)
        return 2
    move = (result['summary'].get('move') or {}).get('status')
    print('move status', move)
    tag = args.tag + '_after'
    info = capture(tag)
    record = measure(info['dir'], tag)
    record['move_status'] = move
    record['run_dir'] = result['run_dir']
    print(json.dumps(record, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
