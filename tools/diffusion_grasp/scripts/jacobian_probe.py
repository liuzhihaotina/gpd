#!/usr/bin/env python3
"""Measure the 2x2 image Jacobian for the pre-close servo (IBVS), without grasping.

    python3 scripts/jacobian_probe.py                # probe at the current pose
    python3 scripts/jacobian_probe.py --color orange

Moves ID6 +40 and ID4 -40, measures how the object centroid shifts in the image, and prints

    du/dID6  du/dID4
    dv/dID6  dv/dID4      (pixels per pulse)

Signs are NOT fixed a priori: the camera rides the wrist, so turning ID6 moves the camera
too. The servo only needs a well-conditioned, consistent Jacobian (|det| > 0.05 and no
near-zero column); the closed loop corrects the rest.

Everything is restored to the starting pose at the end (best effort).
"""
from __future__ import annotations

import argparse
import base64
import io
import sys
import time
from pathlib import Path

sys.path.insert(0, '/ws/tools/pure_vision_grasp/scripts')

import numpy as np
from PIL import Image
from step_client import StepChannel

COLORS = {
    'orange': [(5, 28, 110, 70)],
    'red':    [(0, 12, 110, 60), (168, 180, 110, 60)],
    'yellow': [(28, 40, 110, 90)],
    'green':  [(40, 85, 90, 50)],
    'blue':   [(95, 130, 90, 40)],
}


def grab(channel):
    for _ in range(2):
        r = channel.call({'cmd': 'rgb', 'quality': 95})
        if r.get('image_b64'):
            return Image.open(io.BytesIO(base64.b64decode(r['image_b64']))).convert('RGB')
        time.sleep(0.3)
    raise RuntimeError('no_frame')


def centroid(image, preset):
    a = np.asarray(image.convert('HSV'), dtype=int)
    h, s, v = a[..., 0] * 360 / 255.0, a[..., 1], a[..., 2]
    m = np.zeros(h.shape, bool)
    for lo, hi, smin, vmin in COLORS[preset]:
        m |= (h >= lo) & (h <= hi) & (s >= smin) & (v >= vmin)
    ys, xs = np.nonzero(m)
    if len(xs) < 300:
        return None
    return float(np.median(xs)), float(np.median(ys))


def nudge(channel, deltas):
    return channel.call({'cmd': 'apply', 'deltas': {k: float(v) for k, v in deltas.items()},
                         'max_step': 50, 'tolerance': 10, 'duration': 0.9})


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--color', default='orange', choices=sorted(COLORS))
    ap.add_argument('--step', type=int, default=40)
    args = ap.parse_args()

    with StepChannel() as ch:
        from run_recorded_sequence import read_axes
        start, why = read_axes(ch)
        if start is None:
            raise SystemExit(f'读不到位形：{why}')
        print('起点位形', start)
        p0 = centroid(grab(ch), args.color)
        if p0 is None:
            raise SystemExit(f'画面里找不到 {args.color} 物体：先把它摆到视野中间')

        nudge(ch, {'6': args.step})
        p1 = centroid(grab(ch), args.color) or p0
        nudge(ch, {'6': -args.step})

        nudge(ch, {'4': -args.step})
        p2 = centroid(grab(ch), args.color) or p1
        nudge(ch, {'4': args.step})

        J = np.array([[(p1[0] - p0[0]) / args.step, (p2[0] - p1[0]) / -args.step],
                      [(p1[1] - p0[1]) / args.step, (p2[1] - p1[1]) / -args.step]])
        print(f'\n图像：p0 ({p0[0]:.0f},{p0[1]:.0f}) → ID6+{args.step} ({p1[0]:.0f},{p1[1]:.0f}) '
              f'→ ID4-{args.step} ({p2[0]:.0f},{p2[1]:.0f})')
        print('雅可比 (px/pulse)\n   du/dID6 %+.3f   du/dID4 %+.3f\n   dv/dID6 %+.3f   dv/dID4 %+.3f'
              % (J[0, 0], J[0, 1], J[1, 0], J[1, 1]))
        det = float(np.linalg.det(J))
        col_norm = np.abs(J).sum(axis=0)
        ok = abs(det) > 0.05 and col_norm.min() > 0.1
        print('\ndet %.3f  列绝对值 %.3f / %.3f  ' % (det, col_norm[0], col_norm[1])
              + ('可用' if ok else '退化：某轴几乎不动，伺服会原地打转'))
        try:
            print('逆矩阵 (pulse/px)\n   %s' % np.round(np.linalg.inv(J), 3).tolist())
        except np.linalg.LinAlgError:
            print('雅可比奇异（某轴没动，可能进了死区）：把这一行发出来')
        now, _ = read_axes(ch, quiet=True)
        if now:
            nudge(ch, {k: int(start[k]) - int(now[k]) for k in ('3', '4', '5', '6')
                       if abs(int(start[k]) - int(now[k])) > 3})
        back, _ = read_axes(ch, quiet=True)
        print('\n已尝试回到起点：', back)


if __name__ == '__main__':
    main()
