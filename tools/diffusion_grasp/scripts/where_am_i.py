#!/usr/bin/env python3
"""Where is the object on the table, and how far from the evaluation point?

    python3 scripts/where_am_i.py --object green_block_30mm --target 185,125

Prints the D435i view detection (the same picture the model gets as cam_high) and how far the
object is from the fixed evaluation point. Press Enter to measure again, q to quit.
Rough scale: 1 px ~= 0.6 mm on the table (from the servo gains), so 20 px ~= 1.2 cm.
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
sys.path.insert(0, str(ROOT))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--object', required=True)
    ap.add_argument('--target', required=True, help='eval point as u,v e.g. 185,125')
    ap.add_argument('--tol', type=float, default=25.0, help='accept radius in px')
    args = ap.parse_args()

    prof = json.loads((ROOT / 'data/object_profiles.json').read_text()).get(args.object) or {}
    color = prof.get('color', 'orange')
    tu, tv = (float(x) for x in args.target.split(','))

    os.environ.setdefault('ROS_DOMAIN_ID', '100')      # the D435i runs on domain 100
    import numpy as np
    import ext_cam                                        # noqa: E402 - needs ROS env
    from PIL import Image as _Image

    # same presets as run_v2 / ext_cam --probe
    presets = {'orange': [(5, 28, 110, 70)], 'red': [(345, 360, 100, 40), (0, 15, 100, 40)],
               'navy': [(195, 252, 65, 20)], 'green': [(60, 190, 100, 30)],
               'yellow': [(28, 40, 110, 90)], 'blue': [(200, 255, 140, 30)]}

    while True:
        img = ext_cam.grab(ext_cam.COLOR_TOPIC)
        st = None
        if img is not None:
            hsv = np.asarray(_Image.fromarray(img).convert('HSV'), dtype=int)
            H, S, V = hsv[..., 0] * 360 / 255, hsv[..., 1], hsv[..., 2]
            m = np.zeros(H.shape, bool)
            for lo, hi, smn, vmn in presets.get(color, presets['orange']):
                m |= (H >= lo) & (H <= hi) & (S >= smn) & (V >= vmn)
            if m.sum() >= 300:
                ys, xs = np.nonzero(m)
                st = {'u': float(np.median(xs)), 'v': float(np.median(ys)), 'w': int(xs.max() - xs.min())}
        if not st:
            print('没检出物体：确认相机在跑、物体在画面里、颜色预设与物体一致')
        else:
            u, v = st['u'], st['v']
            du, dv = u - tu, v - tv
            ok = max(abs(du), abs(dv)) <= args.tol
            print(f'当前 u={u:.0f} v={v:.0f}   目标 u={tu:.0f} v={tv:.0f}   '
                  f'差 du={du:+.0f}px({du * 0.6:+.0f}mm) dv={dv:+.0f}px({dv * 0.6:+.0f}mm)  '
                  + ('合格' if ok else '需调整'))
            if not ok:
                hint = []
                hint.append('往右挪' if du < 0 else '往左挪')
                hint.append(f'{abs(du) * 0.6:.0f} mm')
                hint.append('往远处推' if dv > 0 else '往机器人方向挪')
                hint.append(f'{abs(dv) * 0.6:.0f} mm')
                print('   → ' + '，'.join(hint))
        try:
            if input('\n回车=再测一次  q=退出 > ').strip().lower() == 'q':
                break
        except EOFError:
            break


if __name__ == '__main__':
    main()
