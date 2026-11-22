#!/usr/bin/env python3
"""Calibrate "fingertip height in the CAMERA's frame" as a function of joint angles.

    python3 scripts/calibrate_tip_height.py --auto --dry-run      # show the pose grid
    python3 scripts/calibrate_tip_height.py --auto                # drive it, measure, store
    python3 scripts/calibrate_tip_height.py --here                # just measure the current pose
    python3 scripts/calibrate_tip_height.py --fit                 # fit f(ID2..ID6) and save
    python3 scripts/calibrate_tip_height.py --predict             # compare fit vs camera now

Why not plain FK: FK gives the fingertip in ROBOT coordinates, which needs the camera pose
(hand-eye calibration, the thing we keep failing at). Instead this fits joints -> fingertip
height measured IN THE CAMERA FRAME, so it lives in the same frame as the object's top that
the camera measures. Subtract the two and no extrinsic calibration is needed anywhere.

Requires a small bright marker on the fingertip (pink tape by default, `--marker-hsv` to
override). The fit is what survives the marker: at run time the rule reads joints + the
object's top and never needs to see the fingertip again, so the gripper's appearance in the
training data stays unchanged.

Samples go to data/tip_height_samples.jsonl, the fit to data/tip_height_fit.json.
"""
from __future__ import annotations

import argparse
import itertools
import json
import os
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, '/ws/tools/pure_vision_grasp/scripts')

from d435i_scene import COLOR_TOPIC, DEPTH_TOPIC, grab_once                  # noqa: E402
from measure_height import dark_mask, grow_face, mask_foreground, refine_by_depth  # noqa: E402
from align_probe import camera_fx                                           # noqa: E402

SAMPLES = HERE.parent / 'data' / 'tip_height_samples.jsonl'
FIT = HERE.parent / 'data' / 'tip_height_fit.json'
AXES = ('2', '3', '4', '5', '6', '1')

MARKERS = {
    # 粉/品红胶带：场景里没有这种颜色（木块红、绿、蓝、橘都避开）
    'pink': [(285, 345, 90, 90)],
    'yellow': [(25, 45, 120, 120)],
    'white': [(0, 360, 0, 205)],
}


def marker_mask(rgb, presets, min_area=25):
    import cv2
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    H = hsv[..., 0].astype(np.int16) * 2
    S = hsv[..., 1].astype(np.int16)
    V = hsv[..., 2].astype(np.int16)
    m = np.zeros(H.shape, np.uint8)
    for lo, hi, smin, vmin in presets:
        m |= ((H >= lo) & (H <= hi) & (S >= smin) & (V >= vmin)).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, lab, stats, cents = cv2.connectedComponentsWithStats(m, 8)
    cand = [i for i in range(1, n) if stats[i, cv2.CC_STAT_AREA] >= min_area]
    if not cand:
        return None
    i = max(cand, key=lambda k: stats[k, cv2.CC_STAT_AREA])
    return lab == i


def measure(rgb, depth, k, marker_presets):
    """(object top 3D, fingertip 3D) in camera frame, or None bits."""
    fx, fy, cx, cy = k
    arm = None
    import cv2
    arm = cv2.dilate(dark_mask(rgb, depth).astype(np.uint8),
                     np.ones((15, 15), np.uint8)).astype(bool)
    face = grow_face(depth, refine_by_depth(depth, mask_foreground(depth, exclude=arm)))
    obj = None
    if face is not None and face.sum() > 150:
        ys, xs = np.nonzero(face)
        u, v = float(xs.mean()), float(ys.mean())
        d = float(np.median(depth[face]))
        obj = ((u - cx) * d / fx, (v - cy) * d / fy, d)
    m = marker_mask(rgb, marker_presets)
    tip = None
    if m is not None:
        ys, xs = np.nonzero(m)
        u, v = float(xs.mean()), float(ys.mean())
        d = float(np.median(depth[m])) if depth[m].size else 0.0
        if d > 0.05:
            tip = ((u - cx) * d / fx, (v - cy) * d / fy, d)
    return obj, tip


def grab(node):
    rgb = grab_once(node, COLOR_TOPIC, 'rgb')
    depth = grab_once(node, DEPTH_TOPIC, 'depth')
    if rgb is None or depth is None:
        return None, None
    return rgb, np.asarray(depth, np.float32)


def append_sample(axes, obj, tip, note=''):
    dy = (tip[1] - obj[1]) * 1000.0      # + = fingertip LOWER in the camera frame
    row = dict(t=datetime.now().isoformat(timespec='seconds'),
               axes={a: float(axes[a]) for a in AXES},
               obj_depth=round(obj[2], 4), tip_depth=round(tip[2], 4),
               dy_mm=round(dy, 2), note=note)
    SAMPLES.parent.mkdir(parents=True, exist_ok=True)
    with SAMPLES.open('a') as f:
        f.write(json.dumps(row, ensure_ascii=False) + '\n')
    return row


def features(axes):
    a2, a3, a4, a5, a6 = (axes[k] for k in ('2', '3', '4', '5', '6'))
    # vertical motion is dominated by the ID5 feed, but the wrist (ID3) and extension (ID4)
    # change how much a pulse of ID5 buys, so the interaction terms carry that
    return [1.0, a5, a3, a4, a2, a6, a5 * a3 / 1000.0, a5 * a4 / 1000.0, a3 * a4 / 1000.0]


def load_samples():
    if not SAMPLES.exists():
        return []
    return [json.loads(l) for l in SAMPLES.read_text().splitlines() if l.strip()]


def do_fit():
    rows = load_samples()
    if len(rows) < 6:
        raise SystemExit(f'样本只有 {len(rows)} 条，至少 6 条（每个姿态一条）')
    X = np.array([features(r['axes']) for r in rows])
    y = np.array([r['dy_mm'] for r in rows])
    coef, *_ = np.linalg.lstsq(X, y, rcond=None)
    pred = X @ coef
    res = pred - y
    loo = []
    for i in range(len(y)):
        keep = np.arange(len(y)) != i
        c, *_ = np.linalg.lstsq(X[keep], y[keep], rcond=None)
        loo.append(float(X[i] @ c - y[i]))
    out = dict(fit_time=datetime.now().isoformat(timespec='seconds'),
               n=len(rows), axes=list(AXES), coef=[float(c) for c in coef],
               feature='[1, ID5, ID3, ID4, ID2, ID6, ID5*ID3/1e3, ID5*ID4/1e3, ID3*ID4/1e3]',
               resid_mean_mm=float(np.abs(res).mean()), resid_max_mm=float(np.abs(res).max()),
               loo_mean_mm=float(np.mean(np.abs(loo))), loo_max_mm=float(np.max(np.abs(loo))))
    FIT.write_text(json.dumps(out, indent=2, ensure_ascii=False))
    print(f'拟合 {out["n"]} 点：残差 平均 {out["resid_mean_mm"]:.1f} mm / 最大 {out["resid_max_mm"]:.1f} mm')
    print(f'        留一验证：平均 {out["loo_mean_mm"]:.1f} mm / 最大 {out["loo_max_mm"]:.1f} mm')
    print(f'已写 {FIT}')
    return out


def predict(axes):
    if not FIT.exists():
        raise SystemExit('还没有拟合文件，先跑 --fit')
    f = json.loads(FIT.read_text())
    return float(np.dot(f['coef'], features({k: float(axes[k]) for k in AXES})))


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--marker', default='pink', choices=sorted(MARKERS))
    ap.add_argument('--marker-hsv', default=None, help='覆盖，如 "285,345,90,90"')
    ap.add_argument('--min-area', type=int, default=25)
    ap.add_argument('--here', action='store_true', help='测当前姿态一条')
    ap.add_argument('--auto', action='store_true', help='自动走一组姿态')
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--fit', action='store_true')
    ap.add_argument('--predict', action='store_true')
    ap.add_argument('--id3', default='150,200,240')
    ap.add_argument('--id4', default='650,750')
    ap.add_argument('--id5', default='360,400')
    ap.add_argument('--id5-min', type=int, default=300, help='自动模式里 ID5 的下限（防压桌）')
    ap.add_argument('--note', default='')
    args = ap.parse_args()

    if args.fit:
        do_fit()
        return

    presets = MARKERS[args.marker]
    if args.marker_hsv:
        lo, hi, smin, vmin = (int(v) for v in args.marker_hsv.split(','))
        presets = [(lo, hi, smin, vmin)]

    os.environ.setdefault('ROS_DOMAIN_ID', '100')
    import rclpy
    rclpy.init()
    node = rclpy.create_node('calib_tip')
    k = camera_fx(node)

    from step_client import StepChannel
    from run_recorded_sequence import move_to, read_axes
    ch = StepChannel()

    def snapshot(tag=''):
        rgb, depth = grab(node)
        if rgb is None:
            print('  取帧失败，跳过')
            return None
        obj, tip = measure(rgb, depth, k, presets)
        if obj is None or tip is None:
            print(f'  测量失败：物体 {"OK" if obj else "未找到"}，标记 {"OK" if tip else "未找到"}'
                  f'（标记预设 {args.marker}，可用 --marker-hsv 调）')
            return None
        axes, _ = read_axes(ch, quiet=True)
        row = append_sample(axes, obj, tip, note=tag)
        print(f'  ID2 {row["axes"]["2"]:.0f} ID3 {row["axes"]["3"]:.0f} ID4 {row["axes"]["4"]:.0f} '
              f'ID5 {row["axes"]["5"]:.0f} ID6 {row["axes"]["6"]:.0f} → 指尖低 {row["dy_mm"]:+.1f} mm')
        return row

    try:
        if args.predict:
            axes, _ = read_axes(ch, quiet=True)
            p = predict(axes)
            print(f'预测（关节）：指尖相对物体顶面 {p:+.1f} mm（正=更低）')
            snapshot('predict-check')
            return

        if args.here:
            snapshot(args.note or 'here')
            return

        if not args.auto:
            print(__doc__)
            return

        grid = list(itertools.product([int(v) for v in args.id3.split(',')],
                                      [int(v) for v in args.id4.split(',')],
                                      [int(v) for v in args.id5.split(',')]))
        print(f'姿态网格 {len(grid)} 个：ID3 × ID4 × ID5')
        if args.dry_run:
            for i, (a3, a4, a5) in enumerate(grid, 1):
                print(f'  {i:2d}. ID3 {a3}  ID4 {a4}  ID5 {a5}')
            return
        for i, (a3, a4, a5) in enumerate(grid, 1):
            if a5 < args.id5_min:
                print(f'  跳过 ID5 {a5}（低于下限 {args.id5_min}）')
                continue
            print(f'[{i}/{len(grid)}] ID3 {a3} ID4 {a4} ID5 {a5}')
            move_to(ch, {'3': a3, '4': a4, '5': a5}, chunk=20)
            time.sleep(0.4)
            now, _ = read_axes(ch, quiet=True)
            if now is not None:
                off = {k: int(round(now[k])) - v for k, v in
                       (('3', a3), ('4', a4), ('5', a5))}
                if max(abs(v) for v in off.values()) > 15:
                    print(f'  !! 没到位（差 {off}）——大概被桌面挡住，停止自动网格。'
                          f'抬高点重试，或把 --id5 调大。')
                    break
            snapshot(f'grid_{a3}_{a4}_{a5}')
    finally:
        node.destroy_node()
        rclpy.shutdown()
        try:
            ch.close()
        except Exception:
            pass


if __name__ == '__main__':
    main()
