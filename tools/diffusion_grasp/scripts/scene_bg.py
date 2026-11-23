#!/usr/bin/env python3
"""Background subtraction for object detection: shoot an empty table once, then anything that
differs is the object.

    python3 scripts/scene_bg.py --capture                 # 清空桌面，拍一张背景
    python3 scripts/scene_bg.py --objects                 # 现在放物体，看检出结果
    python3 scripts/scene_bg.py --objects --save /tmp/x.jpg

Why: with a depth-threshold detector the object competed with the power strip, the cables and
the arm (20 frames: object centre sigma 30 px, range 93 px — the same size as the 42 mm error
we were trying to fix). A background shot removes every static distractor at once, and the
robot arm is moving so it can be masked separately or simply ignored (it is never in the same
place as the object at the moment we measure).

Stored as data/scene_bg.npz: depth + rgb + intrinsics + timestamp.
"""
from __future__ import annotations

import argparse
import os
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from d435i_scene import COLOR_TOPIC, DEPTH_TOPIC, grab_once            # noqa: E402
from align_probe import camera_fx                                       # noqa: E402

BG = HERE.parent / 'data' / 'scene_bg.npz'


def capture(node, k, frames=8):
    """Average a few frames: one raw D435i frame carries ~1-2 mm of noise plus holes."""
    rgb_acc, dep_acc, n = None, None, 0
    for _ in range(frames):
        rgb = grab_once(node, COLOR_TOPIC, 'rgb')
        dep = grab_once(node, DEPTH_TOPIC, 'depth')
        if rgb is None or dep is None:
            continue
        dep = np.asarray(dep, np.float32)
        rgb_acc = rgb.astype(np.float32) if rgb_acc is None else rgb_acc + rgb
        dep_acc = dep if dep_acc is None else dep_acc + dep
        n += 1
        time.sleep(0.1)
    if n == 0:
        return None, None
    return (rgb_acc / n).astype(np.uint8), dep_acc / n


def find_objects(rgb, dep, k, bg, min_area=300, d_mm=8, z_max=0.50):
    """Blobs whose depth differs from the background by more than d_mm."""
    import cv2
    fx, fy, cx, cy = k
    diff = np.abs(dep - bg['depth'])
    # keep only the table zone: anything past z_max is the wall / shelf / cables behind it,
    # and it appears whenever the background shot ages a little (2026-11-23: a 417 px blob at
    # 0.87 m on the left edge showed up and looked like a second object)
    valid = (dep > 0.15) & (dep < z_max) & (bg['depth'] > 0.15)
    cand = ((diff > d_mm / 1000.0) & valid).astype(np.uint8)
    # the arm moves: it shows up as a difference too. Mask dark plastic and its neighbourhood.
    from measure_height import dark_mask
    dark = cv2.dilate(dark_mask(rgb, dep).astype(np.uint8),
                      np.ones((25, 25), np.uint8)).astype(bool)
    cand[dark] = 0
    cand = cv2.morphologyEx(cand, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    cand = cv2.morphologyEx(cand, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    nb, lab, st, ct = cv2.connectedComponentsWithStats(cand, 8)
    out = []
    for i in range(1, nb):
        a = int(st[i, cv2.CC_STAT_AREA])
        if a < min_area:
            continue
        ys, xs = np.nonzero(lab == i)
        d = float(np.median(dep[lab == i]))
        u, v = float(xs.mean()), float(ys.mean())
        p = np.array([(u - cx) * d / fx, (v - cy) * d / fy, d])
        out.append(dict(area=a, u=u, v=v, depth=d,
                        xyz_mm=[round(float(c) * 1000, 1) for c in p]))
    out.sort(key=lambda o: -o['area'])
    return out, cand


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--capture', action='store_true', help='拍背景（桌面要清空）')
    ap.add_argument('--objects', action='store_true', help='用背景差分找物体')
    ap.add_argument('--save', type=Path, help='叠加图')
    ap.add_argument('--frames', type=int, default=8)
    ap.add_argument('--min-area', type=int, default=300)
    ap.add_argument('--d-mm', type=float, default=8.0, help='和背景差多少毫米算物体')
    ap.add_argument('--z-max', type=float, default=0.50, help='只看这个深度以内（桌面区）')
    ap.add_argument('--tier', action='store_true',
                    help='按相机横向 x 打印档位：A=±30mm，B≤-40mm（左），C≥+40mm（右）')
    args = ap.parse_args()

    os.environ.setdefault('ROS_DOMAIN_ID', '100')
    import rclpy
    rclpy.init()
    node = rclpy.create_node('scene_bg')
    k = camera_fx(node)
    if k is None:
        raise SystemExit('读不到 camera_info（driver 起了吗）')

    if args.capture:
        rgb, dep = capture(node, k, args.frames)
        node.destroy_node(); rclpy.shutdown()
        if rgb is None:
            raise SystemExit('取帧失败')
        BG.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(BG, rgb=rgb, depth=dep,
                            fx=k[0], fy=k[1], cx=k[2], cy=k[3],
                            stamp=time.strftime('%Y-%m-%d %H:%M:%S'))
        ok = float((dep > 0.15).mean())
        print(f'背景已存 {BG}（{args.frames} 帧平均，有效深度 {ok:.0%}，'
              f'深度中位 {np.median(dep[dep>0.15]):.3f} m）')
        return

    if not BG.exists():
        raise SystemExit(f'还没有背景文件 {BG}：先清空桌面跑 --capture')
    bgd = np.load(BG)
    if abs(float(bgd['fx']) - k[0]) > 2:
        print('!! 背景的内参和当前相机不一致（相机可能被重新插拔）——建议重拍背景')
    rgb = grab_once(node, COLOR_TOPIC, 'rgb')
    dep = np.asarray(grab_once(node, DEPTH_TOPIC, 'depth'), np.float32)
    node.destroy_node(); rclpy.shutdown()
    if rgb is None or dep is None:
        raise SystemExit('取帧失败')

    objs, cand = find_objects(rgb, dep, k, {'depth': bgd['depth']},
                              min_area=args.min_area, d_mm=args.d_mm, z_max=args.z_max)
    if not objs:
        raise SystemExit('背景差分没找到物体（物体没放？和背景差太小？）')
    if args.tier and objs:
        x = objs[0]['xyz_mm'][0]
        tier = 'A' if abs(x) <= 30 else ('B（机械臂左侧）' if x <= -40 else
                                         ('C（机械臂右侧）' if x >= 40 else '档外（介于 A 与 B/C 之间）'))
        print(f'>>> 当前档位：{tier}   （相机横向 x {x:+.0f} mm，目标 A=±30 / B≤-40 / C≥+40）')
    for i, o in enumerate(objs[:4], 1):
        print(f'  物体{i}: {o["area"]:5d}px  (u {o["u"]:6.1f} v {o["v"]:6.1f})  '
              f'深度 {o["depth"]:.3f} m  相机坐标 {o["xyz_mm"]} mm')

    if args.save:
        import cv2
        over = rgb.copy()
        over[cand.astype(bool)] = (over[cand.astype(bool)] * 0.4
                                   + np.array([0, 255, 0]) * 0.6).astype(np.uint8)
        for o in objs[:4]:
            cv2.drawMarker(over, (int(o['u']), int(o['v'])), (255, 0, 255),
                           cv2.MARKER_CROSS, 20, 2)
        args.save.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(args.save), over[:, :, ::-1])
        print(f'叠加图 {args.save}')


if __name__ == '__main__':
    main()
