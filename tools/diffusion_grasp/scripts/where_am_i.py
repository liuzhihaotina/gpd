#!/usr/bin/env python3
"""Where is the object on the table, and how far from the evaluation point?

    python3 scripts/where_am_i.py --object red_block_30mm --target 343,125

Uses the largest colour blob (the same detector run_v2 uses), so a red sleeve in the corner
cannot drag the reading around. Prints every candidate blob when there is more than one, so a
wrong reading is obvious instead of mysterious.

IMPORTANT: u/v are measured on the WRIST camera, because that is the picture run_v2 uses
(--skip-detect: detection runs host-side on the wrist frame) and it is what the fixed eval
points refer to. Measuring the D435i instead gives a completely different frame and every
"move left / move away" hint is nonsense (2026-11-19: D435i u went 564->724 while the operator
moved left, and v rose while moving away).

Direction hints are therefore weak - trust the numbers, not the wording:
    v 变小 -> 工具点更远（拟合：v125 -> x 302 mm，v332 -> x 203 mm，来自腕部帧坐标）
    u 变小 / u 变大 -> 左右，现场实测一次即可确定
"""
from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path

AXES_FILE = Path(__file__).resolve().parent.parent / 'data/placement_axes.json'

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
    pil = img if isinstance(img, Image.Image) else Image.fromarray(img)
    hsv = np.asarray(pil.convert('HSV'), dtype=int)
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
    ap.add_argument('--calibrate', action='store_true',
                    help='one-time: teach it which way is "towards the robot" and "robot left" '
                         'in the wrist-camera picture')
    args = ap.parse_args()

    prof = json.loads((ROOT / 'data/object_profiles.json').read_text()).get(args.object) or {}
    color = prof.get('color', 'orange')
    tu, tv = (float(x) for x in args.target.split(','))

    sys.path.insert(0, '/ws/tools/pure_vision_grasp/scripts')
    from step_client import StepChannel                    # noqa: E402

    channel = StepChannel()
    channel.__enter__()

    def wrist_frame():
        import base64
        import io
        from PIL import Image
        for _ in range(2):
            reply = channel.call({'cmd': 'rgb', 'quality': 95})
            if reply.get('image_b64'):
                return Image.open(io.BytesIO(base64.b64decode(reply['image_b64']))).convert('RGB')
        return None

    print('摆好木块后按回车。数字变小 = 接近目标；显示 合格 就可以跑了。')
    while True:
        img = wrist_frame()
        found = blobs(img, color) if img is not None else []
        if not found:
            print('看不到木块（挪到画面中间）')
        else:
            u, v, w, h, area = found[0]
            du, dv = u - tu, v - tv
            px = max(abs(du), abs(dv))
            if px <= args.tol:
                print(f'合格 ✔   （u {u:.0f} v {v:.0f}，偏差 {px:.0f} px）')
            else:
                line = f'偏 {px:.0f} px ≈ {px * 0.6:.0f} mm   （u {u:.0f} v {v:.0f}）'
                if axes:
                    # robot-frame step: solve the 2x2 system built from the calibration
                    near = axes['near']      # (du, dv) for moving TOWARDS the robot
                    left = axes['left']
                    det = near[0] * left[1] - near[1] * left[0]
                    if abs(det) > 1e-6:
                        # want a movement of (-du, -dv) in pixels -> coefficients in (near, left)
                        n = (-du * left[1] + dv * left[0]) / det
                        l = (-dv * near[0] + du * near[1]) / det
                        n_mm, l_mm = n * 0.6, l * 0.6
                        bits = []
                        if abs(n_mm) >= 8:
                            bits.append(f'往{"机器人方向" if n_mm > 0 else "远离机器人"} {abs(n_mm):.0f} mm')
                        if abs(l_mm) >= 8:
                            bits.append(f'往机器人{"左侧" if l_mm > 0 else "右侧"} {abs(l_mm):.0f} mm')
                        if bits:
                            line += '  → ' + '，'.join(bits)
                print(line)
        try:
            if input('回车=再测  q=退出 > ').strip().lower() == 'q':
                break
        except EOFError:
            break


if __name__ == '__main__':
    main()
