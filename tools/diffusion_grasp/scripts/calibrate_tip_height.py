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
    'yellow': [(40, 80, 120, 120)],   # 实测荧光黄：H≈60-70 度，S>120，V>120
    # 白胶带：本场景里白色物体太多（桌面、电源、标签），实测会认错，
    # 只作备选，见 marker_mask_white()；粉色/品红最省事
    'white': None,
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
    # both fingertips are taped: keep the two largest blobs, not just one
    keep = sorted(cand, key=lambda k: -stats[k, cv2.CC_STAT_AREA])[:2]
    return np.isin(lab, keep)


def marker_mask_white(rgb, depth, area=(4, 80), ring_px=12, ring_dark=0.45, near_uv=None):
    """White tape stuck on a black gripper, found by LOCAL contrast, not absolute brightness.

    The table and several cables are white too, so a plain "bright" threshold latches onto
    them. What is unique about the tape is that it sits INSIDE a dark neighbourhood: keep
    bright blobs (V>140, S<110) whose surrounding ring is mostly dark, then prefer the ones
    closest to the object — during calibration the fingertips are over the object.
    """
    import cv2
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    V, S = hsv[..., 2], hsv[..., 1]
    bright = ((V > 140) & (S < 110)).astype(np.uint8)
    bright = cv2.morphologyEx(bright, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    dark = (V < 95).astype(np.uint8)
    n, lab, stats, cents = cv2.connectedComponentsWithStats(bright, 8)
    good = []
    for i in range(1, n):
        a = stats[i, cv2.CC_STAT_AREA]
        if not (area[0] <= a <= area[1]):
            continue
        x, y = int(stats[i, cv2.CC_STAT_LEFT]), int(stats[i, cv2.CC_STAT_TOP])
        w, h = int(stats[i, cv2.CC_STAT_WIDTH]), int(stats[i, cv2.CC_STAT_HEIGHT])
        pad = ring_px
        y0, y1 = max(0, y - pad), min(dark.shape[0], y + h + pad)
        x0, x1 = max(0, x - pad), min(dark.shape[1], x + w + pad)
        box_bright = bright[y0:y1, x0:x1].sum()
        ring_total = max(1, (y1 - y0) * (x1 - x0) - a)
        frac_dark = (dark[y0:y1, x0:x1].sum() - (dark * bright)[y0:y1, x0:x1].sum()) / ring_total
        blob_v = float(V[y0:y1, x0:x1][bright[y0:y1, x0:x1] > 0].mean()) if a else 0.0
        if frac_dark >= ring_dark and blob_v >= 170 and box_bright < (y1 - y0) * (x1 - x0) * 0.35:
            good.append((i, float(cents[i][0]), float(cents[i][1]), int(a), float(frac_dark)))
    if not good:
        return None, []
    if near_uv is not None:
        good.sort(key=lambda g: (g[1] - near_uv[0]) ** 2 + (g[2] - near_uv[1]) ** 2)
    keep = [g[0] for g in good[:2]]
    m = np.isin(lab, keep)
    return m, [(round(g[1], 1), round(g[2], 1), g[3]) for g in good[:4]]


def table_line(depth, k, z_lo=0.20, z_hi=0.70, iters=400, tol=0.004):
    """RANSAC a line Y = a*Z + b through the side view (Z-Y) of the table.

    In the camera's own cross-section the table is a straight line, which is far more stable
    than fitting a 3D plane (that one locked onto the wall). Returns (a, b, inlier_ratio).
    """
    fx, fy, cx, cy = k
    h, w = depth.shape
    vv, uu = np.mgrid[0:h, 0:w]
    m = (depth > z_lo) & (depth < z_hi)
    Z = depth[m][::7]
    Y = ((vv - cy) * depth / fy)[m][::7]
    if len(Z) < 500:
        return None
    rng = np.random.default_rng(0)
    best = (0, None)
    idx = np.arange(len(Z))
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
    """Signed height of a camera-frame point above the table line, in mm (+ = above)."""
    a, b = line[0], line[1]
    return -((p3[1] - (a * p3[2] + b)) / np.sqrt(1 + a * a)) * 1000.0


def measure(rgb, depth, k, marker_presets, near_uv=None):
    """(object top 3D, fingertip 3D, table line) in camera frame."""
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
        near_uv = (u, v) if near_uv is None else near_uv
        d = float(np.median(depth[face]))
        obj = ((u - cx) * d / fx, (v - cy) * d / fy, d)
    if marker_presets is None:
        m, blobs = marker_mask_white(rgb, depth, near_uv=near_uv)
    else:
        m, blobs = marker_mask(rgb, marker_presets), []
    tip = None
    if m is not None:
        ys, xs = np.nonzero(m)
        u, v = float(xs.mean()), float(ys.mean())
        d = float(np.median(depth[m])) if depth[m].size else 0.0
        if d > 0.05:
            tip = ((u - cx) * d / fx, (v - cy) * d / fy, d)
    return obj, tip, table_line(depth, k)


def overlay(rgb, depth, k, marker_presets, path):
    import cv2
    arm = cv2.dilate(dark_mask(rgb, depth).astype(np.uint8),
                     np.ones((15, 15), np.uint8)).astype(bool)
    face = grow_face(depth, refine_by_depth(depth, mask_foreground(depth, exclude=arm)))
    near_uv = None
    if face is not None:
        ys_, xs_ = np.nonzero(face)
        near_uv = (float(xs_.mean()), float(ys_.mean()))
    if marker_presets is None:
        m, blobs = marker_mask_white(rgb, depth, near_uv=near_uv)
    else:
        m, blobs = marker_mask(rgb, marker_presets), []
    over = rgb.copy()
    if face is not None:
        over[face] = (over[face] * 0.35 + np.array([0, 255, 0]) * 0.65).astype(np.uint8)
    if m is not None:
        over[m] = (over[m] * 0.2 + np.array([255, 0, 255]) * 0.8).astype(np.uint8)
        ys, xs = np.nonzero(m)
        cv2.drawMarker(over, (int(xs.mean()), int(ys.mean())), (0, 255, 255),
                       cv2.MARKER_CROSS, 20, 2)
    path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(path), over[:, :, ::-1])
    return blobs


def grab(node):
    rgb = grab_once(node, COLOR_TOPIC, 'rgb')
    depth = grab_once(node, DEPTH_TOPIC, 'depth')
    if rgb is None or depth is None:
        return None, None
    return rgb, np.asarray(depth, np.float32)


def append_sample(axes, obj, tip, line, note=''):
    dy = (tip[1] - obj[1]) * 1000.0 if obj else None   # + = fingertip LOWER in the camera frame
    row = dict(t=datetime.now().isoformat(timespec='seconds'),
               axes={a: float(axes[a]) for a in AXES},
               obj_depth=None if obj is None else round(obj[2], 4),
               tip_depth=round(tip[2], 4),
               dy_mm=None if dy is None else round(dy, 2),
               tip_above_table_mm=round(above_table(tip, line), 2) if line else None,
               obj_above_table_mm=(round(above_table(obj, line), 2)
                                   if (obj is not None and line) else None),
               note=note)
    SAMPLES.parent.mkdir(parents=True, exist_ok=True)
    with SAMPLES.open('a') as f:
        f.write(json.dumps(row, ensure_ascii=False) + '\n')
    return row


def target_value(row):
    return row.get('tip_above_table_mm')


def features(axes):
    a2, a3, a4, a5, a6 = (axes[k] for k in ('2', '3', '4', '5', '6'))
    # vertical motion is dominated by the ID5 feed, but the wrist (ID3) and extension (ID4)
    # change how much a pulse of ID5 buys, so the interaction terms carry that
    return [1.0, a5, a3, a4, a2, a6, a5 * a3 / 1000.0, a5 * a4 / 1000.0, a3 * a4 / 1000.0]


def load_samples():
    if not SAMPLES.exists():
        return []
    return [json.loads(l) for l in SAMPLES.read_text().splitlines() if l.strip()]


def fk_features(axes):
    """[1, tool_z] in mm.

    Height above a horizontal table is just (tool z - table z), so the only honest regressor
    is the FK z. Adding x/y lowered the in-sample residual a little but made extrapolation
    worse (the y coefficient was pure collinearity: 74 mm where z+offset says 44).
    """
    import arm_kinematics as K
    p = K.fk({k: float(axes[k]) for k in ('1', '2', '3', '4', '5', '6')})
    return [1.0, p[2] * 1000]


def do_fit():
    rows = [r for r in load_samples() if target_value(r) is not None]
    if len(rows) < 6:
        raise SystemExit(f'样本只有 {len(rows)} 条，至少 6 条（每个姿态一条）')
    X = np.array([fk_features(r['axes']) for r in rows])
    y = np.array([target_value(r) for r in rows])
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
               target='tip_above_table_mm', model='fk_z',
               feature='[1, FK_z]  (mm)；h = a·z + b',
               resid_mean_mm=float(np.abs(res).mean()), resid_max_mm=float(np.abs(res).max()),
               loo_mean_mm=float(np.mean(np.abs(loo))), loo_max_mm=float(np.max(np.abs(loo))),
               domain={k: [float(min(r['axes'][k] for r in rows)),
                           float(max(r['axes'][k] for r in rows))] for k in ('3', '4', '5')})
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
    ap.add_argument('--save-overlay', type=Path, help='存一张检测叠加图，确认标记找对了')
    ap.add_argument('--min-area', type=int, default=25)
    ap.add_argument('--here', action='store_true', help='测当前姿态一条')
    ap.add_argument('--goto', default=None,
                    help='先移动再测，如 "3:110,4:780,5:350"（只接受 ID2..ID6）')
    ap.add_argument('--auto', action='store_true', help='自动走一组姿态')
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--fit', action='store_true')
    ap.add_argument('--predict', action='store_true')
    ap.add_argument('--id3', default='120,180,240')
    ap.add_argument('--id4', default='720,800')
    ap.add_argument('--id5', default='380,450,520')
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

    def obj_depth_reference():
        ds = [r['obj_depth'] for r in load_samples()
              if r['note'].startswith('grid_') and r.get('obj_depth')]
        return float(np.median(ds)) if len(ds) >= 5 else None

    def snapshot(tag=''):
        rgb, depth = grab(node)
        if rgb is None:
            print('  取帧失败，跳过')
            return None
        obj, tip, line = measure(rgb, depth, k, presets)
        if tip is None or line is None:
            print(f'  测量失败：标记 {"OK" if tip else "未找到"}，桌面线 {"OK" if line else "未找到"}'
                  f'（标记预设 {args.marker}，可用 --marker-hsv 调）')
            return None
        if obj is not None:
            ref = obj_depth_reference()
            if ref is not None and abs(obj[2] - ref) > 0.010:
                print(f'  （物体深度 {obj[2]:.3f} 偏离参考 {ref:.3f}，多半被夹爪挡了；'
                      f'不影响"指尖离桌面"这条通道）')
                obj = None
        axes, _ = read_axes(ch, quiet=True)
        if args.save_overlay:
            blobs = overlay(rgb, depth, k, presets, args.save_overlay)
            print(f'  叠加图 {args.save_overlay}  标记块 {blobs}')
        row = append_sample(axes, obj, tip, line, note=tag)
        extra = '' if row['dy_mm'] is None else f'，比物体顶面低 {row["dy_mm"]:+.1f} mm'
        print(f'  ID3 {row["axes"]["3"]:.0f} ID4 {row["axes"]["4"]:.0f} ID5 {row["axes"]["5"]:.0f} '
              f'→ 指尖离桌面 {row["tip_above_table_mm"]:+.1f} mm{extra}')
        return row

    try:
        if args.predict:
            axes, _ = read_axes(ch, quiet=True)
            p = predict(axes)
            print(f'预测（关节）：指尖离桌面 {p:+.1f} mm')
            snapshot('predict-check')
            return

        if args.goto:
            tgt = {}
            for part in args.goto.split(','):
                k_, v_ = part.split(':')
                tgt[k_.strip()] = int(v_)
            print(f'移动到 {tgt}')
            move_to(ch, tgt, chunk=20)
            time.sleep(0.4)
            now, _ = read_axes(ch, quiet=True)
            if now is not None:
                off = {k: int(round(now[k])) - v for k, v in tgt.items()}
                if max(abs(v) for v in off.values()) > 15:
                    print(f'  !! 没到位（差 {off}），可能被挡住；仍然测量')
            axes, _ = read_axes(ch, quiet=True)
            if FIT.exists():
                print(f'预测（关节）：指尖离桌面 {predict(axes):+.1f} mm')
            snapshot(args.note or 'goto')
            return

        if args.here:
            if FIT.exists():
                axes0, _ = read_axes(ch, quiet=True)
                print(f'预测（关节）：指尖离桌面 {predict(axes0):+.1f} mm')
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
