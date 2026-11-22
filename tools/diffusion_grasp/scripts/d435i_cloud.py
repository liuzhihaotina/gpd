#!/usr/bin/env python3
"""One D435i frame -> RGB + depth + point-cloud views, so the cloud can be judged by eye.

    python3 scripts/d435i_cloud.py --out /tmp/d435i_cloud.png

Panels:
  1 RGB with the detected object (green) and gripper tip (magenta)
  2 depth colour map
  3 cloud seen from the camera (coloured by depth)
  4 SIDE VIEW: camera-frame height Y vs depth Z — this is the one that answers "how high is
    that thing above the table", because it is a metric cross-section, not a picture
  5 TOP VIEW: X vs Z

Camera-frame axes follow the pinhole model with the intrinsics from camera_info:
  X = (u - cx) * d / fx,  Y = (v - cy) * d / fy,  Z = d      (Y points DOWN the image)
"""
from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from d435i_scene import COLOR_TOPIC, DEPTH_TOPIC, grab_once                  # noqa: E402
from measure_height import dark_mask, mask_foreground, refine_by_depth, grow_face  # noqa: E402
from align_probe import camera_fx, gripper_tip                              # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', type=Path, default=Path('/tmp/d435i_cloud.png'))
    ap.add_argument('--max-depth', type=float, default=0.9)
    ap.add_argument('--step', type=int, default=2, help='每 N 个像素取一个点')
    ap.add_argument('--npz', type=Path, help='把点云存成 npz')
    args = ap.parse_args()

    os.environ.setdefault('ROS_DOMAIN_ID', '100')
    import rclpy
    rclpy.init()
    node = rclpy.create_node('d435i_cloud')
    try:
        k = camera_fx(node)
        rgb = grab_once(node, COLOR_TOPIC, 'rgb')
        depth = grab_once(node, DEPTH_TOPIC, 'depth')
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if rgb is None or depth is None or k is None:
        raise SystemExit('收不到 D435i 数据：driver 起了吗（start_d435i_domain100.sh）')
    depth = np.asarray(depth, np.float32)
    fx, fy, cx, cy = k

    h, w = depth.shape
    vv, uu = np.mgrid[0:h, 0:w]
    valid = (depth > 0.12) & (depth < args.max_depth)

    Z = depth
    X = (uu - cx) * Z / fx
    Y = (vv - cy) * Z / fy

    keep = valid[::args.step, ::args.step]
    cloud = np.stack([X[::args.step, ::args.step][keep],
                      Y[::args.step, ::args.step][keep],
                      Z[::args.step, ::args.step][keep]], 1)
    colors = rgb[::args.step, ::args.step][keep] / 255.0

    # landmarks
    arm = None
    import cv2
    arm = cv2.dilate(dark_mask(rgb, depth).astype(np.uint8), np.ones((15, 15), np.uint8)).astype(bool)
    seed = refine_by_depth(depth, mask_foreground(depth, exclude=arm))
    face = grow_face(depth, seed)
    obj = None
    if face is not None and face.sum() > 200:
        ys, xs = np.nonzero(face)
        ou, ov = float(xs.mean()), float(ys.mean())
        od = float(np.median(depth[face]))
        obj = (ou, ov, od)
    tip = gripper_tip(rgb, depth, near_uv=(obj[0], obj[1]) if obj else None)

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig = plt.figure(figsize=(15, 11))
    ax1 = fig.add_subplot(2, 3, 1)
    ax1.imshow(rgb)
    ax1.set_title('RGB')
    if obj:
        ax1.plot(obj[0], obj[1], 'g+', ms=16, mew=2)
    if tip:
        ax1.plot(tip['u'], tip['v'], 'm+', ms=16, mew=2)
    ax1.set_xlim(0, w); ax1.set_ylim(h, 0)

    ax2 = fig.add_subplot(2, 3, 2)
    im = ax2.imshow(np.where(valid, depth, np.nan), cmap='turbo', vmin=0.15, vmax=args.max_depth)
    ax2.set_title(f'depth (m), valid {valid.sum()}')
    plt.colorbar(im, ax=ax2, fraction=0.046)

    ax3 = fig.add_subplot(2, 3, 3)
    ax3.imshow(rgb)
    mask_over = np.zeros((h, w, 3), np.uint8)
    if face is not None:
        mask_over[face] = (0, 255, 0)
    if arm is not None:
        mask_over[arm] = (255, 0, 0)
    ax3.imshow(mask_over, alpha=0.45)
    ax3.set_title('detected: object face green / arm red')

    ax4 = fig.add_subplot(2, 3, 4)
    sc = ax4.scatter(cloud[:, 2], cloud[:, 1], c=cloud[:, 2], s=0.7, cmap='turbo')
    ax4.invert_yaxis()
    ax4.set_xlabel('Z  depth (m)'); ax4.set_ylabel('Y  camera height (m)')
    ax4.set_title('SIDE VIEW (Z-Y): metric cross-section')
    ax4.grid(alpha=0.3)
    if obj:
        yz_obj = (ov - cy) * od / fy
        ax4.plot(od, yz_obj, 'g+', ms=18, mew=2.5, label='object top')
    if tip and tip.get('depth'):
        yz_tip = (tip['v'] - cy) * tip['depth'] / fy
        ax4.plot(tip['depth'], yz_tip, 'm+', ms=18, mew=2.5, label='fingertip')
    ax4.legend(loc='best', fontsize=8)

    ax5 = fig.add_subplot(2, 3, 5)
    ax5.scatter(cloud[:, 2], cloud[:, 0], c=cloud[:, 2], s=0.7, cmap='turbo')
    ax5.set_xlabel('Z  depth (m)'); ax5.set_ylabel('X  camera horizontal (m)')
    ax5.set_title('TOP VIEW (Z-X)')
    ax5.grid(alpha=0.3)

    ax6 = fig.add_subplot(2, 3, 6)
    ax6.hist(cloud[:, 2], bins=120)
    ax6.set_xlabel('Z (m)'); ax6.set_ylabel('points')
    ax6.set_title(f'points {len(cloud)}')
    ax6.grid(alpha=0.3)

    fig.tight_layout()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.out, dpi=110)
    print(f'图 {args.out}')
    print(f'点数 {len(cloud)}   深度 {cloud[:,2].min():.3f}–{cloud[:,2].max():.3f} m   '
          f'fx {fx:.1f} fy {fy:.1f} cx {cx:.1f} cy {cy:.1f}')
    if obj:
        print(f'物体顶面 (u {obj[0]:.0f}, v {obj[1]:.0f}) 深度 {obj[2]:.3f} m')
    if tip:
        print(f'夹爪尖   (u {tip["u"]:.0f}, v {tip["v"]:.0f}) 深度 {tip["depth"]}')

    if args.npz:
        np.savez_compressed(args.npz, cloud=cloud, colors=colors,
                            fx=fx, fy=fy, cx=cx, cy=cy, depth=depth, rgb=rgb)
        print(f'点云 {args.npz}')


if __name__ == '__main__':
    main()
