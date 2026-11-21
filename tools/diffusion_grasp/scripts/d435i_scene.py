#!/usr/bin/env python3
"""Relative scene measurement from the D435i: table plane + object height above it.

    python3 scripts/d435i_scene.py --color orange
    python3 scripts/d435i_scene.py --color red --save data/scene.json

Deliberately uses only RELATIVE quantities: the table plane comes from the depth frame
itself (RANSAC) and the object height is (object depth - plane). No camera intrinsics, no
camera pose, no camera->robot extrinsics are needed, so the camera can be picked up and
re-aimed freely. What it does NOT give: the object's X/Y in the robot frame.

Requires the driver (topics /camera/camera/...). Start it with
    bash /ws/docs/真机/tmp/commands/start_d435i_domain100.sh
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

try:
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
except ImportError as exc:                                   # pragma: no cover
    raise SystemExit(f'需要 ROS2 python 环境（在容器内跑）：{exc}')

COLOR_TOPIC = '/camera/camera/color/image_raw'
DEPTH_TOPIC = '/camera/camera/aligned_depth_to_color/image_raw'

# Measured presets (same as run_v2.SERVO_COLORS): the green block is teal (H ~160), the blue
# cuboid H 226-230, so these must not be guessed from the colour name.
COLORS = {
    'orange': [(5, 28, 110, 70)],
    'red':    [(345, 360, 100, 40), (0, 15, 100, 40)],
    'green':  [(60, 190, 100, 30)],
    'blue':   [(200, 255, 140, 30)],
    'navy':   [(195, 252, 65, 20)],
    'yellow': [(28, 40, 110, 90)],
}


def grab_once(node, topic, kind):
    box = {}
    def cb(msg):
        if kind == 'rgb':
            a = np.ndarray((msg.height, msg.width, 3), np.uint8, buffer=msg.data,
                           strides=(msg.step, 3, 1)).copy()
            box['img'] = a[:, :, ::-1] if msg.encoding == 'bgr8' else a
        else:
            dt = np.dtype('>f4' if msg.is_bigendian else '<f4') if msg.encoding == '32FC1' \
                 else np.dtype('>u2' if msg.is_bigendian else '<u2')
            d = np.ndarray((msg.height, msg.width), dt, buffer=msg.data,
                           strides=(msg.step, dt.itemsize)).copy().astype(np.float32)
            box['img'] = d / 1000.0 if dt == np.uint16 else d
    sub = node.create_subscription(Image, topic, cb, qos_profile_sensor_data)
    t0 = time.time()
    while 'img' not in box and time.time() - t0 < 8.0:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_subscription(sub)
    return box.get('img')


def plane_from_depth(depth, iters=300, thresh=0.004):
    """RANSAC a plane from valid depth pixels. Returns (normal, offset, inlier_ratio)."""
    h, w = depth.shape
    yy, xx = np.mgrid[0:h, 0:w]
    valid = depth > 0.05
    if valid.sum() < 5000:
        return None
    idx = np.flatnonzero(valid.ravel())
    best = (0, None)
    rng = np.random.default_rng(0)
    for _ in range(iters):
        pick = rng.choice(idx, 3, replace=False)
        p = np.stack([xx.ravel()[pick], yy.ravel()[pick], depth.ravel()[pick]], 1)
        n = np.cross(p[1] - p[0], p[2] - p[0])
        norm = np.linalg.norm(n)
        if norm < 1e-9:
            continue
        n = n / norm
        d = -n @ p[0]
        dist = np.abs(n[0] * xx.ravel()[idx] + n[1] * yy.ravel()[idx]
                      + n[2] * depth.ravel()[idx] + d) / abs(n[2])
        cnt = int((dist < thresh).sum())
        if cnt > best[0]:
            best = (cnt, (n, d))
    if best[1] is None:
        return None
    n, d = best[1]
    return n, d, best[0] / len(idx)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--color', default='orange', choices=sorted(COLORS))
    ap.add_argument('--save', type=Path)
    args = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node('d435i_scene')
    try:
        rgb = grab_once(node, COLOR_TOPIC, 'rgb')
        depth = grab_once(node, DEPTH_TOPIC, 'depth')
    finally:
        node.destroy_node(); rclpy.shutdown()
    if rgb is None or depth is None:
        raise SystemExit('拿不到画面：驱动没起？先跑 start_d435i_domain100.sh')
    print(f'rgb {rgb.shape}  depth {depth.shape}  有效深度 {(depth > 0).mean():.1%}')

    pl = plane_from_depth(depth)
    if pl is None:
        raise SystemExit('点云里找不到平面：把相机对着桌面，别让桌面占比太小')
    n, d, ratio = pl
    print(f'桌面平面：法向 {np.round(n, 3)}  内点率 {ratio:.0%}')

    # 物体：颜色掩码 → 掩码内深度的中位值 → 与平面的差
    import colorsys
    hsv = np.array([colorsys.rgb_to_hsv(*(p / 255.0)) for p in rgb.reshape(-1, 3)]).reshape(rgb.shape)
    H, S, V = hsv[..., 0] * 360, hsv[..., 1] * 255, hsv[..., 2] * 255
    mask = np.zeros(H.shape, bool)
    for lo, hi, smin, vmin in COLORS[args.color]:
        mask |= (H >= lo) & (H <= hi) & (S >= smin) & (V >= vmin)
    if mask.sum() < 300:
        raise SystemExit(f'画面里找不到 {args.color} 物体（掩码 {int(mask.sum())} 像素）')
    z_obj = float(np.median(depth[mask]))
    # 平面在该像素处的深度（用平面方程解 depth）
    ys, xs = np.nonzero(mask)
    z_plane = - (n[0] * xs + n[1] * ys + d) / n[2]
    z_plane = float(np.median(z_plane))
    height_mm = (z_plane - z_obj) * 1000.0
    print(f'物体掩码 {int(mask.sum())} px，物体深度 {z_obj:.3f} m，桌面在该处 {z_plane:.3f} m')
    print(f'→ 物体高出桌面 {height_mm:.1f} mm')

    out = {'color': args.color, 'plane_normal': n.round(4).tolist(), 'plane_d': round(d, 4),
           'inlier_ratio': round(ratio, 3), 'object_depth_m': round(z_obj, 4),
           'table_depth_mm': round(height_mm, 1), 'at': time.strftime('%Y-%m-%d %H:%M:%S')}
    if args.save:
        args.save.write_text(json.dumps(out, indent=1))
        print('写入', args.save)


if __name__ == '__main__':
    main()
