#!/usr/bin/env python3
"""Grab one frame from the D435i (ROS topic) and save it as JPEG, optionally with depth.

    python3 scripts/ext_cam.py --out /tmp/x.jpg            # one shot, for testing
    python3 scripts/ext_cam.py --probe                     # just list topics + one frame size
    python3 scripts/ext_cam.py --out /tmp/x.jpg --depth /tmp/x_depth.npz
                                                           # colour + depth + 3ch encoding

Design notes:
  * one process per frame is ~0.4 s (rclpy init dominates) but keeps run_v2 free of ROS state
  * the camera is deliberately NOT calibrated: only the RGB is stored, and training-time
    augmentation (crop/shift/rotation, 10% blank) is expected to absorb the pose changes
"""
from __future__ import annotations

import argparse
import sys
import time

import os

import numpy as np

os.environ.setdefault('ROS_DOMAIN_ID', '100')      # 驱动在 domain 100；不设会静默等 8 s
os.environ.setdefault('FASTDDS_BUILTIN_TRANSPORTS', 'UDPv4')

COLOR_TOPIC = '/camera/camera/color/image_raw'
DEPTH_TOPIC = '/camera/camera/aligned_depth_to_color/image_raw'


def grab(topic=COLOR_TOPIC, timeout_s=4.0):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    rclpy.init()
    node = rclpy.create_node('ext_cam_once')
    box = {}

    def cb(msg):
        a = np.ndarray((msg.height, msg.width, 3), np.uint8, buffer=msg.data,
                       strides=(msg.step, 3, 1)).copy()
        box['img'] = a[:, :, ::-1] if msg.encoding == 'bgr8' else a

    sub = node.create_subscription(Image, topic, cb, qos_profile_sensor_data)
    t0 = time.time()
    while 'img' not in box and time.time() - t0 < timeout_s:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_subscription(sub)
    node.destroy_node()
    rclpy.shutdown()
    return box.get('img')


def probe_report(img, color: str | None = None):
    """Tell the operator whether the camera framing is usable (no calibration needed)."""
    h, w, _ = img.shape
    from PIL import Image as _Image
    hsv = np.asarray(_Image.fromarray(img).convert('HSV'), dtype=int)
    H, S, V = hsv[..., 0] * 360 / 255, hsv[..., 1], hsv[..., 2]
    presets = {'orange': [(5, 28, 110, 70)], 'red': [(345, 360, 100, 40), (0, 15, 100, 40)],
               'navy': [(195, 252, 65, 20)], 'green': [(60, 190, 100, 30)],
               'yellow': [(28, 40, 110, 90)], 'blue': [(200, 255, 140, 30)]}
    if color:
        presets = {color: presets[color]} if color in presets else presets
    best = None
    for name, ranges in presets.items():
        m = np.zeros(H.shape, bool)
        for lo, hi, smn, vmn in ranges:
            m |= (H >= lo) & (H <= hi) & (S >= smn) & (V >= vmn)
        if m.sum() >= 300:
            ys, xs = np.nonzero(m)
            best = (name, int(m.sum()), float(np.median(xs)), float(np.median(ys)))
            break
    dark = (V < 60) & (S < 90)
    print(f'frame {w}x{h}  mean {img.mean():.0f}  暗色像素(夹爪) {dark.mean():.1%}')
    if best is None:
        print('画面里没有可识别的物体：把物体放进视野，或调整 --probe 的颜色')
        return 0
    name, n, cx, cy = best
    margin = min(cx, w - cx, cy, h - cy)
    print(f'物体 {name}: {n} px，中心 ({cx:.0f},{cy:.0f})，离最近图像边界 {margin:.0f} px')
    if margin < 0.08 * min(w, h):
        print('!! 物体太靠边：相机往后挪或抬高一点，让它落在画面中部（这样抓取过程才不会出框）')
    elif n > 0.25 * w * h:
        print('!! 物体占画面过大：相机太近，往后挪')
    else:
        print('取景可以：物体在画面中部，留有余量')
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out')
    ap.add_argument('--probe', action='store_true')
    ap.add_argument('--topic', default=COLOR_TOPIC)
    ap.add_argument('--depth', default=None,
                    help='also write an npz with raw depth (uint16 mm), the 3-channel '
                         'encoding (PNG next to it) and the fitted table plane')
    ap.add_argument('--stats', default=None,
                    help='colour preset: report depth validity/height inside that ROI')
    ap.add_argument('--color', default=None,
                    help='only look for this colour preset (orange/red/navy/green/yellow/blue)')
    args = ap.parse_args()
    img = grab(args.topic)
    if img is None:
        print('no frame: 驱动没起？ bash /ws/docs/真机/tmp/commands/start_d435i_domain100.sh', file=sys.stderr)
        return 1
    if args.probe or not args.out:
        return probe_report(img, args.color)
    from PIL import Image
    Image.fromarray(img).save(args.out, quality=90)

    if args.depth:
        import depth_encode as de
        got = de.grab_all()
        if got is None or got[1] is None:
            print('!! 深度帧没取到，只存了 RGB', file=sys.stderr)
            return 0
        color, depth, K = got
        K = K or (604.7, 604.7, depth.shape[1] / 2, depth.shape[0] / 2)
        plane = de.fit_plane_ransac(depth, K)
        enc = de.encode(depth, K, plane)
        np.savez_compressed(args.depth, depth=depth.astype(np.float32),
                            encoded=enc, K=np.array(K),
                            plane=np.array(plane[0].tolist() + [plane[1]]) if plane else np.zeros(4))
        Image.fromarray(enc).save(str(args.depth).replace('.npz', '_rgb.png'))
        st = de.measure(depth, K, plane)
        print(f"   深度：有效 {st['valid_ratio']:.1%}  桌面平面 {'未拟合' if plane is None else 'ok'}")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
