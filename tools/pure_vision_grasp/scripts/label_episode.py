#!/usr/bin/env python3
"""Decide whether a grasp succeeded, from three wrist-camera snapshots.

Why not a single lift
---------------------
2026-10-29 00:00 the label said success but the operator saw a failure.  Two
effects combined:

  * the block was clipped by the bottom border (``y_top`` 328 with ``w`` 126 in a
    400 px image), so the red centroid used for ``v`` was biased upward and no
    longer measured position;
  * the lift only realised 22 of 25 pulses, so the gap between "held" (small Δv)
    and "free" (large Δv) shrank towards the threshold.

The fix is to make the signal unambiguous instead of tuning a threshold:

  1. **validity**: the block must be fully inside the frame before the lift, or
     the episode is labelled ``unknown`` and not used;
  2. **lift**: 50 pulses instead of 25, doubling the free case;
  3. **release**: open the gripper and measure again — a held block either drops
     or shrinks (``w`` falls as it moves away), a block that was never gripped
     does not move at all.

So the label needs three snapshots: before lift, after lift, after release.
``success = held_during_lift and moved_after_release``.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from step_client import StepChannel  # noqa: E402

FRAME_H = 400
SIDE_ROI = (0.30, 0.80, 0.35, 0.95)   # 侧视里木块可能出现的位置（比例）
RISE_PX = 40                          # 侧视中抬升 50 pulse 后木块应上移的像素（≈13 mm）
FRAME_W = 640
EDGE_MARGIN = 6          # pixels closer than this to a border counts as clipped
LIFT_PULSES = 50
HELD_DV = 25.0           # |Δv| below this after a 50-pulse lift => still with the gripper
RELEASE_DV = 20.0        # |Δv| above this after release => the block fell
RELEASE_DW = 8.0         # or the block moved away (w shrank by this much)


def look(features, label):
    return {'label': label,
            'u': features.get('u'), 'v': features.get('v'),
            'y_top': features.get('y_top'), 'y_bot': features.get('y_bot'),
            'w': features.get('w'), 's': features.get('s')}


def valid(snap):
    """The block must be fully visible for any position claim to be meaningful."""
    if snap['u'] is None or snap['v'] is None or snap['w'] in (None, 0):
        return False, 'block_not_detected'
    if snap['y_top'] is None or snap['y_bot'] is None:
        return False, 'no_bbox'
    if snap['y_top'] <= EDGE_MARGIN:
        return False, 'clipped_top'
    if snap['y_bot'] >= FRAME_H - EDGE_MARGIN:
        return False, 'clipped_bottom'
    return True, None


def decide(before, lifted, released):
    """Pure decision function, so it can be tested without the robot."""
    problems = []
    for snap, name in ((before, 'before'), (lifted, 'after_lift')):
        ok, why = valid(snap)
        if not ok:
            problems.append(f'{name}:{why}')
    if problems:
        return {'success': None, 'reason': 'invalid_measurement',
                'details': problems}

    dv_lift = lifted['v'] - before['v']
    dw_lift = (lifted['w'] or 0) - (before['w'] or 0)
    held = abs(dv_lift) < HELD_DV

    dv_rel = None
    dw_rel = None
    moved_after_release = None
    if released and released['v'] is not None and released['w'] is not None:
        dv_rel = released['v'] - lifted['v']
        dw_rel = released['w'] - (lifted['w'] or 0)
        moved_after_release = abs(dv_rel) > RELEASE_DV or dw_rel < -RELEASE_DW

    success = bool(held and (moved_after_release is not False))
    reason = 'held_and_released' if held and moved_after_release else (
        'not_held' if not held else 'held_but_did_not_move_after_release')
    return {'success': success, 'reason': reason,
            'dv_lift': round(dv_lift, 2), 'dw_lift': round(dw_lift, 2),
            'dv_release': None if dv_rel is None else round(dv_rel, 2),
            'dw_release': None if dw_rel is None else round(dw_rel, 2),
            'moved_after_release': moved_after_release}


def measure(channel):
    features = channel.call({'cmd': 'features'})
    return look(features, '')


def side_snapshot(tag, out_dir):
    """Capture the D435i side view and return the red block bbox, or None."""
    try:
        import numpy as np
        from PIL import Image
        import d435i_align as side
    except Exception as exc:                      # camera not on this machine
        return {'error': 'side_camera_unavailable:' + type(exc).__name__}
    path = Path(out_dir) / f'side_{tag}'
    path.mkdir(parents=True, exist_ok=True)
    try:
        side.capture(path)                        # writes rgb.png / depth / metadata
    except Exception as exc:
        return {'error': 'side_capture_failed:' + str(exc)[:120]}
    try:
        rgb = np.asarray(Image.open(path / 'rgb.png').convert('RGB'))
    except Exception as exc:
        return {'error': 'side_read_failed:' + type(exc).__name__}
    h, w = rgb.shape[:2]
    x0, x1, y0, y1 = (int(w * SIDE_ROI[0]), int(w * SIDE_ROI[1]),
                      int(h * SIDE_ROI[2]), int(h * SIDE_ROI[3]))
    block = side._red_bbox(rgb, (x0, x1, y0, y1))
    return {'dir': str(path), 'block_bbox': block,
            'block_bottom_y': None if block is None else block[3],
            'frame_wh': [w, h]}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--episode-dir', required=True)
    parser.add_argument('--episode', default='')
    parser.add_argument('--lift', type=int, default=LIFT_PULSES)
    parser.add_argument('--release-to', type=int, default=300,
                        help='gripper target when releasing')
    parser.add_argument('--side', action='store_true',
                        help='use the D435i side view as an independent observer (recommended)')
    parser.add_argument('--no-release', action='store_true',
                        help='skip the release probing (label from lift only)')
    args = parser.parse_args(argv)

    out = Path(args.episode_dir)
    with StepChannel() as channel:
        before = measure(channel)
        channel.call({'cmd': 'apply', 'deltas': {'3': -args.lift}})
        time.sleep(0.5)
        lifted = measure(channel)

        released = None
        if not args.no_release:
            channel.call({'cmd': 'open', 'to': args.release_to, 'tolerance': 16})
            time.sleep(1.2)
            released = measure(channel)

    verdict = decide(before, lifted, released)

    side_result = None
    if args.side:
        # 侧视是独立观察者：夹住的木块会跟着上升，留在桌上的不会
        side_before = side_snapshot('before', out)
        side_after = side_snapshot('after', out)
        raise_px = None
        if (side_before.get('block_bottom_y') is not None
                and side_after.get('block_bottom_y') is not None):
            raise_px = side_before['block_bottom_y'] - side_after['block_bottom_y']
        side_result = {'before': side_before, 'after': side_after,
                       'raise_px': raise_px,
                       'held': None if raise_px is None else bool(raise_px >= RISE_PX)}
        if side_result['held'] is not None:
            verdict['side_camera_success'] = side_result['held']
            verdict['success'] = side_result['held']
            verdict['reason'] = ('side_camera_held' if side_result['held']
                                 else 'side_camera_not_held')
    record = {'episode': args.episode, 'ts': time.strftime('%Y-%m-%d %H:%M:%S'),
              'lift_pulses': args.lift, 'released_to': None if args.no_release else args.release_to,
              'before': before, 'after_lift': lifted, 'after_release': released,
              'side': side_result, **verdict}
    (out / 'label.json').write_text(json.dumps(record, ensure_ascii=False, indent=1))
    print(json.dumps(verdict, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
