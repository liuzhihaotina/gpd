#!/usr/bin/env python3
"""Judge a grasp from the LAST wrist image of an episode, no arm motion needed.

The discriminating quantity
---------------------------
When the jaws actually straddle the block, the block's top edge sits well ABOVE
the two fingertip blobs: the fingers are gripping the block's middle, so the
block continues upward past them.  When the jaws close above the block, the
finger tops are level with (or higher than) the block's top edge.

Measured on 2026-10-29, block-top minus finger-top in pixels (more negative =
block extends higher above the finger):

    episode       left   right   operator verdict
    001156         -52     -42   success
    001336         -26     -16   success (borderline)
    001501          -8      -1   failure
    000020          -8      +3   failure

This judges **pose only** (did the jaws end up around the block), not whether the
close succeeded; that still needs the gripper stall value.

Everything else on these frames is unusable: the block is clipped by the bottom
border, so its centroid, ``v``, and the apparent width all mislead.  The top
edge is the one measurement clipping cannot fake.

Usage
-----
    python3 scripts/grasp_pose_check.py <episode_dir_or_image> [...]
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image

HD = Path('/ws/tools/arm_visual_servo_external/src/human_direct')
sys.path.insert(0, str(HD))
import capture_red_block_rgb as feats  # noqa: E402

SHADOW_SPILL = 120   # 手指暗块横向伸出木块超过这个值即认为混入阴影
GRASP_MAX = -15      # block top at least 15 px above the finger top => straddled
MISS_MIN = -8        # block top within 8 px of the finger top => closed above it


def bottom_blobs(rgb, bottom_margin=6, min_pixels=200):
    """Dark blobs that are CUT BY THE BOTTOM BORDER — i.e. the two fingers.

    The generic tip detector also picks up table shadows: the 2026-10-29 09:58
    episodes had a large shadow in the upper left whose top edge (y=312) sat
    above the block top (316), which turned a good grasp into POSE_MISS.  At the
    grasp pose the fingers always run out of the bottom of the frame, shadows do
    not, so requiring ``y1 >= height - margin`` selects exactly the fingers.
    """
    mask = ((rgb.astype(np.int32).sum(axis=2) < 3 * 68)
            & ((rgb.astype(np.int32).max(axis=2) - rgb.astype(np.int32).min(axis=2)) < 58))
    height, width = mask.shape
    mask[:int(height * 0.78)] = False
    seen = np.zeros(mask.shape, dtype=bool)
    blobs = []
    for y0, x0 in zip(*np.where(mask)):
        if seen[y0, x0]:
            continue
        stack, seen[y0, x0] = [(y0, x0)], True
        points = []
        while stack:
            y, x = stack.pop()
            points.append((y, x))
            for yy, xx in ((y - 1, x), (y + 1, x), (y, x - 1), (y, x + 1)):
                if 0 <= yy < height and 0 <= xx < width and mask[yy, xx] and not seen[yy, xx]:
                    seen[yy, xx] = True
                    stack.append((yy, xx))
        if len(points) < min_pixels:
            continue
        ys = [p[0] for p in points]
        xs = [p[1] for p in points]
        if max(ys) < height - bottom_margin:
            continue
        blobs.append({'x0': int(min(xs)), 'x1': int(max(xs)), 'y0': int(min(ys)),
                      'y1': int(max(ys)), 'pixels': len(points)})
    return blobs


def red_top_edge(rgb, corners):
    """Median top edge of the red mask over the block's central columns.

    The median over a central band ignores shadowed and specular columns, which
    bias a plain bbox ``min(y)``.
    """
    r, g, b = (rgb[:, :, c].astype(np.int32) for c in range(3))
    mask = (r > 90) & (r * 100 > 135 * g) & (r * 100 > 135 * b) & (r - g > 25)
    xs = [v[0] for v in corners.values() if v]
    x0, x1 = int(min(xs)), int(max(xs))
    c0 = int(x0 + (x1 - x0) * 0.25)
    c1 = int(x0 + (x1 - x0) * 0.75)
    tops = []
    for x in range(max(0, c0), min(rgb.shape[1], c1)):
        column = mask[:, x]
        if column.any():
            tops.append(int(np.argmax(column)))
    if not tops:
        return None
    return int(np.median(tops))


def evaluate(image_path):
    rgb = np.asarray(Image.open(image_path).convert('RGB'))
    block = feats.locate_red(rgb)
    corners = block.get('bounding_box_corners_xy_px')
    if not corners:
        return {'image': str(image_path), 'verdict': 'UNCERTAIN',
                'reason': 'block_not_found'}
    block_top = red_top_edge(rgb, corners)
    blobs = sorted(bottom_blobs(rgb), key=lambda b: -b['pixels'])[:2]
    if len(blobs) < 2 or block_top is None:
        return {'image': str(image_path), 'verdict': 'UNCERTAIN',
                'reason': 'fingers_or_block_top_missing',
                'block_top': block_top, 'finger_blobs': len(blobs)}
    blobs.sort(key=lambda b: b['x0'])
    left, right = blobs[0], blobs[1]
    # 阴影会与手指连成一片，把块的顶/左边界一起吞掉。手指暗块不可能横向
    # 伸出木块 120 px 以外（实测正常集 57–68 px，被阴影污染的 182–190 px）。
    xs = [v[0] for v in corners.values() if v]
    block_x0, block_x1 = int(min(xs)), int(max(xs))
    over_left = block_x0 - left['x0']
    over_right = right['x1'] - block_x1
    if over_left > SHADOW_SPILL or over_right > SHADOW_SPILL:
        return {'image': str(image_path), 'verdict': 'UNCERTAIN',
                'reason': 'finger_blob_contaminated_by_shadow',
                'block_top': block_top, 'block_x0': block_x0, 'block_x1': block_x1,
                'over_left': over_left, 'over_right': over_right,
                'left_blob': [left['x0'], left['x1'], left['y0']],
                'right_blob': [right['x0'], right['x1'], right['y0']]}
    left_top, right_top = left['y0'], right['y0']
    dl = block_top - left_top
    dr = block_top - right_top
    worst = max(dl, dr)          # the weaker side decides
    if worst <= GRASP_MAX:
        verdict, reason = 'POSE_OK', 'block_extends_above_fingers'
    elif worst >= MISS_MIN:
        verdict, reason = 'POSE_MISS', 'fingers_level_with_or_above_block_top'
    else:
        verdict, reason = 'UNCERTAIN', 'between_thresholds'
    return {'image': str(image_path), 'verdict': verdict, 'reason': reason,
            'block_top': block_top, 'left_finger_top': left_top,
            'right_finger_top': right_top,
            'block_minus_left': dl, 'block_minus_right': dr,
            'left_blob': [blobs[0]['x0'], blobs[0]['x1'], blobs[0]['y0']],
            'right_blob': [blobs[1]['x0'], blobs[1]['x1'], blobs[1]['y0']],
            'worst_side': worst, 'grasp_max': GRASP_MAX, 'miss_min': MISS_MIN}


def last_image(episode_dir):
    images = sorted(Path(episode_dir).glob('*pose10*.png')) or \
        sorted(Path(episode_dir).glob('*.png'))
    return images[-1] if images else None


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('paths', nargs='+', help='episode dirs or image files')
    parser.add_argument('--json', action='store_true')
    args = parser.parse_args(argv)

    rows = []
    for raw in args.paths:
        path = Path(raw)
        image = path if path.is_file() else last_image(path)
        if image is None:
            rows.append({'image': str(path), 'verdict': 'UNCERTAIN',
                         'reason': 'no_image'})
            continue
        rows.append(evaluate(image))

    if args.json:
        print(json.dumps(rows, ensure_ascii=False, indent=1))
    else:
        print(f"{'verdict':<13} {'block_top':>9} {'L':>5} {'R':>5} {'宝-L':>6} {'宝-R':>6}  image")
        for row in rows:
            if 'block_top' in row and 'left_finger_top' in row:
                print(f"{row['verdict']:<13} {row['block_top']:>9} "
                      f"{row['left_finger_top']:>5} {row['right_finger_top']:>5} "
                      f"{row['block_minus_left']:>6} {row['block_minus_right']:>6}  "
                      f"{Path(row['image']).parent.name}")
            else:
                print(f"{row['verdict']:<13} {'-':>9} {'-':>5} {'-':>5} {'-':>6} {'-':>6}  "
                      f"{Path(row['image']).parent.name}  ({row.get('reason')})")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
