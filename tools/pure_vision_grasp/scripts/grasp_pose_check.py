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

GRASP_MAX = -15      # block top at least 15 px above the finger top => straddled
MISS_MIN = -8        # block top within 8 px of the finger top => closed above it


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
    tips = feats.locate_gripper_tip_candidates(rgb)
    left = tips.get('left') or {}
    right = tips.get('right') or {}
    lbox = left.get('bounding_box_xyxy_inclusive_px')
    rbox = right.get('bounding_box_xyxy_inclusive_px')
    if not (lbox and rbox) or block_top is None:
        return {'image': str(image_path), 'verdict': 'UNCERTAIN',
                'reason': 'fingers_or_block_top_missing',
                'block_top': block_top}
    left_top, right_top = int(lbox[1]), int(rbox[1])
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
