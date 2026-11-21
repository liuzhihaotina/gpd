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
        print('教学三下（30 秒，只做一次）：')
        u0, v0 = measure('1) 木块放在机器人正前方，回车 > ')
        u1, v1 = measure('2) 把木块往机器人方向（靠近底座）挪 8-10 cm，回车 > ')
        u2, v2 = measure('3) 从位置 2 再往机器人左侧挪 8-10 cm，回车 > ')
        AXES_FILE.parent.mkdir(parents=True, exist_ok=True)
        AXES_FILE.write_text(json.dumps({'near': [u1 - u0, v1 - v0],
                                         'left': [u2 - u1, v2 - v1],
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
                line = f'偏 {px:.0f} px ≈ {px * MM_PER_PX:.0f} mm   （u {u:.0f} v {v:.0f}）'
                if axes:
                    nx, ny = axes['near']
                    lx, ly = axes['left']
                    det = nx * ly - ny * lx
                    if abs(det) > 1e-6:
                        n = (-du * ly + dv * lx) / det      # steps towards the robot
                        l = (-dv * nx + du * ny) / det      # steps towards robot-left
                        step = float(axes.get('step_mm', 100))
                        n_mm, l_mm = n * step, l * step
                        bits = []
                        if abs(n_mm) >= 8:
                            bits.append(f'往{"机器人方向" if n_mm > 0 else "远离机器人"} '
                                        f'{abs(n_mm):.0f} mm')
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
