#!/usr/bin/env python3
"""Where is the object on the table, and how far from the evaluation point?

    python3 scripts/where_am_i.py --object red_block_30mm --target 343,125

Uses the largest colour blob (the same detector run_v2 uses), so a red sleeve in the corner
cannot drag the reading around. Prints every candidate blob when there is more than one, so a
wrong reading is obvious instead of mysterious.

Robot-frame directions (measured, not guessed):
    v 变小 -> 离机器人更远      v125 -> 工具点 x 302 mm, v332 -> x 203 mm
    u 变小 -> 机器人右侧        measured 2026-11-19: the operator pushed the block to the
                                robot's left and u went 564 -> 668 -> 724, i.e. u grows towards
                                the robot's LEFT. (The earlier "u 大 = 右侧" reading came from
                                the ID6 table, which uses the image/operator sense, not the arm's.)
"""
from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))

PRESETS = {'orange': [(5, 28, 110, 70)], 'red': [(345, 360, 100, 40), (0, 15, 100, 40)],
           'navy': [(195, 252, 65, 20)], 'green': [(60, 190, 100, 30)],
           'yellow': [(28, 40, 110, 90)], 'blue': [(200, 255, 140, 30)]}


def blobs(img, color, min_area=300):
    """All colour blobs sorted by area: [(u, v, w, h, area)]."""
    import numpy as np
    import cv2
    from PIL import Image
    hsv = np.asarray(Image.fromarray(img).convert('HSV'), dtype=int)
    H, S, V = hsv[..., 0] * 360 / 255, hsv[..., 1], hsv[..., 2]
    m = np.zeros(H.shape, np.uint8)
    for lo, hi, smn, vmn in PRESETS.get(color, PRESETS['orange']):
        m[((H >= lo) & (H <= hi) & (S >= smn) & (V >= vmn))] = 1
    n, _, stats, cents = cv2.connectedComponentsWithStats(m, 8)
    out = []
    for i in range(1, n):
        area = int(stats[i, cv2.CC_STAT_AREA])
        if area < min_area:
            continue
        out.append((float(cents[i][0]), float(cents[i][1]),
                    int(stats[i, cv2.CC_STAT_WIDTH]), int(stats[i, cv2.CC_STAT_HEIGHT]), area))
    return sorted(out, key=lambda b: -b[4])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--object', required=True)
    ap.add_argument('--target', required=True, help='eval point as u,v e.g. 343,125')
    ap.add_argument('--tol', type=float, default=25.0, help='accept radius in px')
    args = ap.parse_args()

    prof = json.loads((ROOT / 'data/object_profiles.json').read_text()).get(args.object) or {}
    color = prof.get('color', 'orange')
    tu, tv = (float(x) for x in args.target.split(','))

    os.environ.setdefault('ROS_DOMAIN_ID', '100')
    import ext_cam

    while True:
        img = ext_cam.grab(ext_cam.COLOR_TOPIC)
        found = blobs(img, color) if img is not None else []
        if not found:
            print('没检出物体：相机没出图 / 物体不在画面 / 颜色预设不对')
        else:
            u, v, w, h, area = found[0]
            if len(found) > 1:
                others = ', '.join(f'({b[0]:.0f},{b[1]:.0f}) {b[4]}px' for b in found[1:4])
                print(f'注意：画面里有 {len(found)} 块 {color} 色区域，取最大的；其余 {others}')
            du, dv = u - tu, v - tv
            ok = max(abs(du), abs(dv)) <= args.tol
            print(f'物体 u={u:.0f} v={v:.0f}  {w}×{h}px {area}px   '
                  f'目标 u={tu:.0f} v={tv:.0f}   差 du={du:+.0f} dv={dv:+.0f}px  '
                  + ('合格 ✔' if ok else '需调整'))
            if not ok:
                move = []
                if abs(du) > args.tol:
                    move.append(f'往机器人{"右侧" if du > 0 else "左侧"}挪 {abs(du) * 0.6:.0f} mm')
                if abs(dv) > args.tol:
                    move.append(f'往{"远离机器人" if dv > 0 else "靠近机器人"}方向挪 '
                                f'{abs(dv) * 0.6:.0f} mm')
                print('   → ' + '，'.join(move))
        try:
            if input('\n回车=再测一次  q=退出 > ').strip().lower() == 'q':
                break
        except EOFError:
            break


if __name__ == '__main__':
    main()
