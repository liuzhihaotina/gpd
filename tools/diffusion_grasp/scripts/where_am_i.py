#!/usr/bin/env python3
"""Where is the object, and how far from the fixed evaluation point?

    python3 scripts/where_am_i.py --object red_block_30mm --target 343,125
    python3 scripts/where_am_i.py --object red_block_30mm --target 343,125 --calibrate

Measured on the WRIST camera, because that is the frame run_v2 uses (--skip-detect means
detection runs host-side on the wrist image) and it is what the fixed eval points refer to.
Measuring the D435i instead gives a different frame and every move hint becomes nonsense
(2026-11-19: the D435i u went 564 -> 724 while the operator was moving the block to the
robot's left).

--calibrate teaches, once, which way is "towards the robot" and "robot left" in that picture,
and stores it in data/placement_axes.json. After that every reading ends with a move hint in
robot terms.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
AXES_FILE = ROOT / 'data/placement_axes.json'
sys.path.insert(0, str(HERE))
sys.path.insert(0, '/ws/tools/pure_vision_grasp/scripts')

PRESETS = {'orange': [(5, 28, 110, 70)], 'red': [(345, 360, 100, 40), (0, 15, 100, 40)],
           'navy': [(195, 252, 65, 20)], 'green': [(60, 190, 100, 30)],
           'yellow': [(28, 40, 110, 90)], 'blue': [(200, 255, 140, 30)]}
MM_PER_PX = 0.6


def blobs(img, color, min_area=300):
    """Colour blobs, largest first: [(u, v, w, h, area)]."""
    import cv2
    import numpy as np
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
                    help='one-time: teach which way is "towards the robot" and "robot left"')
    args = ap.parse_args()

    prof = json.loads((ROOT / 'data/object_profiles.json').read_text()).get(args.object) or {}
    color = prof.get('color', 'orange')
    tu, tv = (float(x) for x in args.target.split(','))

    import base64
    import io
    from PIL import Image
    from step_client import StepChannel

    try:
        channel = StepChannel()
    except Exception as exc:                               # noqa: BLE001
        raise SystemExit(f'机械臂通道打不开：{exc}\n'
                         '先跑 python3 /ws/tools/pure_vision_grasp/scripts/step_client.py kill 清残留')
    channel.__enter__()
    try:
        _main(args, channel, color, tu, tv)
    finally:
        try:
            channel.__exit__(None, None, None)
        except Exception:                                  # noqa: BLE001
            pass


def _main(args, channel, color, tu, tv):
    import base64
    import io
    from PIL import Image

    def wrist_frame():
        for _ in range(2):
            reply = channel.call({'cmd': 'rgb', 'quality': 95})
            if reply.get('image_b64'):
                return Image.open(io.BytesIO(base64.b64decode(reply['image_b64']))).convert('RGB')
        return None

    def measure(prompt):
        while True:
            try:
                input(prompt)
            except EOFError:
                raise SystemExit('需要交互输入')
            found = blobs(wrist_frame(), color)
            if not found:
                print('   看不到木块，再试一次')
                continue
            u, v = found[0][0], found[0][1]
            print(f'   记录 u={u:.0f} v={v:.0f}')
            return u, v

    if args.calibrate:
        # All directions are named from the OPERATOR's side. "Robot left" flips depending on
        # whether you stand in front of the arm or behind it, and that ambiguity produced a
        # calibration whose left/right was inverted (2026-11-21 记录, 2026-11-22 现场复核).
        print('教学三下（30 秒，只做一次）。左右都按**机械臂自己**的方向说'
              '（机械臂的左手边 = 它自己伸出去时的左边）：')
        u0, v0 = measure('1) 木块放在机械臂正前方，回车 > ')
        u1, v1 = measure('2) 把木块往"靠近机械臂底座"的方向挪 10 cm，回车 > ')
        u2, v2 = measure('3) 从位置 2 起，把木块往**机械臂的左手边**（横着挪，不前后）10 cm，回车 > ')
        import math
        n_len = math.hypot(u1 - u0, v1 - v0) or 1.0
        l_len = math.hypot(u2 - u1, v2 - v1) or 1.0
        cosang = ((u1 - u0) * (u2 - u1) + (v1 - v0) * (v2 - v1)) / (n_len * l_len)
        if abs(cosang) > 0.5:
            print(f'!! 这两步方向不够垂直（cos={cosang:+.2f}）：前后那步混了横向，'
                  f'提示会偏。可以再跑一次 --calibrate，或者先按像素数字摆。')
        AXES_FILE.parent.mkdir(parents=True, exist_ok=True)
        AXES_FILE.write_text(json.dumps({'near': [u1 - u0, v1 - v0],
                                         'left': [u2 - u1, v2 - v1],
                                         'view': 'operator',
                                         'step_mm': 100}, indent=1))
        print(f'已保存 {AXES_FILE.relative_to(ROOT)}')
        return

    axes = json.loads(AXES_FILE.read_text()) if AXES_FILE.exists() else None
    if not axes:
        print('（还没校准方向：先跑一次 --calibrate，之后就会给出机器人方向的提示）')
    print('摆好木块后按回车。数字变小 = 接近目标；显示 合格 就开跑。')
    while True:
        found = blobs(wrist_frame(), color)
        if not found:
            print('看不到木块（挪到画面中间）')
        else:
            u, v = found[0][0], found[0][1]
            du, dv = u - tu, v - tv
            px = max(abs(du), abs(dv))
            if px <= args.tol:
                print(f'合格 ✔   （u {u:.0f} v {v:.0f}，偏差 {px:.0f} px）')
            else:
                line = (f'偏 {px:.0f} px ≈ {px * MM_PER_PX:.0f} mm   '
                        f'（u {u:.0f} v {v:.0f}，目标 {tu:.0f} {tv:.0f}）')
                # Give the arrow in PIXELS, not in "robot left/right": the left/right mapping
                # recorded on 2026-11-21 was contradicted by live moves on 2026-11-22 (u went
                # 199 -> 475 while the operator moved the block left), so the words mislead.
                # Pixels are unambiguous: move it until the number shrinks.
                parts = []
                if abs(du) >= 3:
                    parts.append(f'u {"减小" if du > 0 else "增大"} {abs(du):.0f} px'
                                 f'（≈{abs(du) * MM_PER_PX:.0f} mm）')
                if abs(dv) >= 3:
                    parts.append(f'v {"减小" if dv > 0 else "增大"} {abs(dv):.0f} px'
                                 f'（≈{abs(dv) * MM_PER_PX:.0f} mm）')
                if parts:
                    line += '\n  → 让 ' + '，'.join(parts) + '（按数字走，挪完再测，变小就是对了）'
                if axes:
                    nx, ny = axes['near']
                    lx, ly = axes['left']
                    det = nx * ly - ny * lx
                    if abs(det) > 1e-6:
                        n = (-du * ly + dv * lx) / det      # + = towards the robot base
                        l = (-dv * nx + du * ny) / det      # + = operator's left
                        step = float(axes.get('step_mm', 100))
                        bits = []
                        if abs(n) * step >= 8:
                            bits.append(f'往{"机械臂方向" if n > 0 else "远离机械臂"} '
                                        f'{abs(n) * step:.0f} mm')
                        if abs(l) * step >= 8:
                            bits.append(f'往{"机械臂左侧" if l > 0 else "机械臂右侧"} '
                                        f'{abs(l) * step:.0f} mm')
                        if bits:
                            line += '\n  → ' + '，'.join(bits) + \
                                    '（若和上面的像素方向冲突，以像素为准）'
                print(line)
        try:
            if input('回车=再测  q=退出 > ').strip().lower() == 'q':
                break
        except EOFError:
            break


if __name__ == '__main__':
    main()
