#!/usr/bin/env python3
"""Joint angles -> height of the fingertips above the table, plus the object's top height.

    python3 scripts/tip_height.py --here                # read joints, print the height
    python3 scripts/tip_height.py --object-height       # also measure the object top (camera)

The fit (data/tip_height_fit.json) is a physical mapping: h(joints) is a height above the
table plane, so it does not care where the camera stands. What it DOES depend on is the table
and the robot base: change either and rerun scripts/calibrate_tip_height.py.

Runtime rule for closing (not applied here, only reported):
    close when  h(joints) <= h_object_top - 10 mm
"""
from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

FIT = HERE.parent / 'data' / 'tip_height_fit.json'


def load_fit(path=FIT):
    if not Path(path).exists():
        return None
    return json.loads(Path(path).read_text())


def features(axes):
    a2, a3, a4, a5, a6 = (float(axes[k]) for k in ('2', '3', '4', '5', '6'))
    return [1.0, a5, a3, a4, a2, a6, a5 * a3 / 1000.0, a5 * a4 / 1000.0, a3 * a4 / 1000.0]


def predict(axes, fit=None):
    """Height of the fingertips above the table, mm (bigger = higher).

    Two models live in the fit file:
      'joints' - linear in joint angles. Fits well inside the sampled box and extrapolates
                 catastrophically (129 mm where the truth was ~30 mm).
      'fk'     - linear in the forward-kinematics tool position. Physically it is just
                 "tool height minus table height", so extrapolation stays sane.
    New fits are 'fk'; old ones still work.
    """
    fit = fit or load_fit()
    if fit is None:
        return None
    if fit.get('model') == 'fk_z':
        import arm_kinematics as K
        p = K.fk({k: float(axes[k]) for k in ('1', '2', '3', '4', '5', '6')})
        return float(np.dot(fit['coef'], [1.0, p[2] * 1000]))
    if fit.get('model') == 'fk':
        import arm_kinematics as K
        p = K.fk({k: float(axes[k]) for k in ('1', '2', '3', '4', '5', '6')})
        return float(np.dot(fit['coef'], [1.0, p[0] * 1000, p[1] * 1000, p[2] * 1000]))
    return float(np.dot(fit['coef'], features({k: float(axes[k]) for k in ('2', '3', '4', '5', '6')})))


def table_line(depth, k, z_lo=0.20, z_hi=0.70, iters=400, tol=0.004):
    fx, fy, cx, cy = k
    h, w = depth.shape
    vv, uu = np.mgrid[0:h, 0:w]
    m = (depth > z_lo) & (depth < z_hi)
    Z = depth[m][::7]
    Y = ((vv - cy) * depth / fy)[m][::7]
    if len(Z) < 500:
        return None
    rng = np.random.default_rng(0)
    idx = np.arange(len(Z))
    best = (0, None)
    for _ in range(iters):
        i, j = rng.choice(idx, 2, replace=False)
        if abs(Z[i] - Z[j]) < 0.05:
            continue
        a = (Y[i] - Y[j]) / (Z[i] - Z[j])
        b = Y[i] - a * Z[i]
        n = int((np.abs(Y - (a * Z + b)) < tol).sum())
        if n > best[0]:
            best = (n, (a, b))
    if best[1] is None:
        return None
    a, b = best[1]
    return a, b, best[0] / len(Z)


def above_table(p3, line):
    a, b = line[0], line[1]
    return -((p3[1] - (a * p3[2] + b)) / np.sqrt(1 + a * a)) * 1000.0


def object_top_height(rgb, depth, k):
    """Height of the object's top face above the table, mm, from one D435i frame."""
    import cv2
    from measure_height import dark_mask, grow_face, mask_foreground, refine_by_depth
    fx, fy, cx, cy = k
    line = table_line(depth, k)
    if line is None:
        return None, None
    arm = cv2.dilate(dark_mask(rgb, depth).astype(np.uint8),
                     np.ones((15, 15), np.uint8)).astype(bool)
    face = grow_face(depth, refine_by_depth(depth, mask_foreground(depth, exclude=arm)))
    if face is None or face.sum() < 150:
        return None, line
    ys, xs = np.nonzero(face)
    u, v = float(xs.mean()), float(ys.mean())
    d = float(np.median(depth[face]))
    p = ((u - cx) * d / fx, (v - cy) * d / fy, d)
    return above_table(p, line), line


def measure_from_ros():
    """One D435i frame -> (object top height, table line). Returns (None, None) on failure."""
    os.environ.setdefault('ROS_DOMAIN_ID', '100')
    try:
        import rclpy
        from d435i_scene import COLOR_TOPIC, DEPTH_TOPIC, grab_once
        from align_probe import camera_fx
    except Exception:
        return None, None
    rclpy.init()
    node = rclpy.create_node('tip_height')
    try:
        k = camera_fx(node)
        rgb = grab_once(node, COLOR_TOPIC, 'rgb')
        depth = grab_once(node, DEPTH_TOPIC, 'depth')
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if rgb is None or depth is None or k is None:
        return None, None
    return object_top_height(rgb, np.asarray(depth, np.float32), k)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--object-height', action='store_true', help='顺带用 D435i 量物体顶面离桌面')
    args = ap.parse_args()
    sys.path.insert(0, '/ws/tools/pure_vision_grasp/scripts')
    from step_client import StepChannel
    from run_recorded_sequence import read_axes

    fit = load_fit()
    if fit is None:
        raise SystemExit('没有 data/tip_height_fit.json，先跑 calibrate_tip_height.py --fit')
    with StepChannel() as ch:
        axes, _ = read_axes(ch, quiet=True)
    h = predict(axes, fit)
    print(f'关节 {dict((k, int(axes[k])) for k in "23456")}')
    print(f'指尖离桌面 {h:+.1f} mm   （拟合 LOO 平均 {fit["loo_mean_mm"]:.1f} mm）')
    if args.object_height:
        h_obj, line = measure_from_ros()
        if h_obj is None:
            print('物体顶面：测不到（被挡住 / 没找到 / 相机没起）')
        else:
            print(f'物体顶面离桌面 {h_obj:.1f} mm  （桌面线 a={line[0]:.3f} b={line[1]:.3f}）')
            print(f'→ 闭爪目标：指尖 ≤ {h_obj - 10:.1f} mm（顶面下方 10 mm）')


if __name__ == '__main__':
    main()
