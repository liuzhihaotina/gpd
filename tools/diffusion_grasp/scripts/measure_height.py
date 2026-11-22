#!/usr/bin/env python3
"""Measure any object's height above the table from the D435i — no colour preset needed.

    python3 scripts/measure_height.py --calibrate --known-mm 30 --label green_block_30mm
    python3 scripts/measure_height.py --color green                  # use a measured preset
    python3 scripts/measure_height.py --fg                           # depth foreground only

Why this exists: RANSAC-fitting the whole table plane jitters 18 mm, because it sometimes
locks onto the background. Restricting the table search to a DEPTH BAND just behind the
object (d_obj+5 mm .. d_obj+60 mm) removes the gripper (much nearer) and the background
(much farther), and the median of that band is stable to ~0.5 mm.

There is still a systematic bias: the object mask includes a sliver of its front face, so the
measured height runs high, and the error grows with distance (measured +0 / +2 / +7 mm at
0.38 / 0.27 / 0.36 m). One calibration shot on a known object fits  bias = k*d + b  and every
later reading subtracts it. That is the whole "one-shot metric alignment" trick: measure a
known length once, then trust cheap relative measurements.

Output also suggests a close height (table + max(6 mm, 0.35*h)), which is where a 5-DOF
parallel gripper actually gets a hold on objects 20-60 mm tall.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from d435i_scene import COLORS, DEPTH_TOPIC, COLOR_TOPIC, grab_once      # noqa: E402

CALIB_PATH = Path(__file__).resolve().parent.parent / 'data' / 'height_calibration.json'
BAND_NEAR = 0.005       # ignore anything within 5 mm of the object (its own sliver)
BAND_FAR = 0.070        # ... and anything more than 60 mm behind it (no object is taller)
MASK_GUARD_PX = 25      # dilate the object mask before sampling the table


def _hsv(rgb):
    import cv2
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    return (hsv[..., 0].astype(np.int16) * 360 // 180,
            hsv[..., 1].astype(np.int16),
            hsv[..., 2].astype(np.int16))


def mask_color(rgb, color):
    if color not in COLORS:
        raise SystemExit(f'未实测的颜色预设：{color}（可选 {sorted(COLORS)}）')
    import cv2
    H, S, V = _hsv(rgb)
    m = np.zeros(H.shape, bool)
    for lo, hi, smin, vmin in COLORS[color]:
        m |= (H >= lo) & (H <= hi) & (S >= smin) & (V >= vmin)
    m = cv2.morphologyEx(m.astype(np.uint8), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    return m.astype(bool)


def refine_by_depth(depth, mask, tol=0.03, min_px=400):
    """Drop pixels whose depth is far from the median (stray far matches, occluders).

    A colour preset can also match a green cable 60 cm away; one such pixel group drags the
    median depth by tens of mm. Keeping only the depth mode of the mask is more robust than
    taking the largest connected blob, which fails when the object is partly occluded.
    """
    if mask is None or mask.sum() < min_px:
        return None
    d = float(np.median(depth[mask]))
    for _ in range(3):
        keep = mask & (np.abs(depth - d) < tol)
        if keep.sum() < min_px:
            return None
        d_new = float(np.median(depth[keep]))
        if abs(d_new - d) < 1e-4:
            return keep
        d = d_new
    return mask & (np.abs(depth - d) < tol)


BG_K = 101          # background window: must be wider than an object (30 mm at 0.35 m ≈ 50 px)


def dark_mask(rgb, depth):
    """Black plastic = the arm. Excluding it keeps foreground detection on real objects."""
    import cv2
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    m = ((hsv[..., 2] < 75) & (hsv[..., 1] < 110) & (depth > 0.12) & (depth < 0.55))
    return cv2.morphologyEx(m.astype(np.uint8), cv2.MORPH_CLOSE,
                            np.ones((5, 5), np.uint8)).astype(bool)


def mask_foreground(depth, min_area=600, drop_mm=20, exclude=None, bg_k=BG_K):
    """Object-agnostic: anything at least `drop_mm` nearer than its own neighbourhood.

    A 31x31 window is smaller than a 3 cm block, so the block's own interior pushes its local
    mean down and the block disappears; hence the wide default window.
    """
    import cv2
    valid = depth > 0.15
    z = (depth * 1000).astype(np.float32)
    bg = cv2.blur(cv2.blur(z, (bg_k, bg_k)), (bg_k, bg_k)) / 1000.0
    fg = ((valid & (depth < bg - drop_mm / 1000.0))).astype(np.uint8)
    fg = cv2.morphologyEx(fg, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    if exclude is not None:
        fg[exclude] = 0                      # e.g. the arm's own pixels
    n, lab, stats, cents = cv2.connectedComponentsWithStats(fg, 8)
    if n <= 1:
        return None
    order = [i for i in range(1, n) if stats[i, cv2.CC_STAT_AREA] >= min_area]
    if not order:
        return None
    i = max(order, key=lambda k: stats[k, cv2.CC_STAT_AREA])
    return lab == i


def fit_plane(depth, mask):
    """Least-squares plane z = a*u + b*v + c over the mask pixels (the top face is planar)."""
    ys, xs = np.nonzero(mask)
    if len(xs) < 100:
        return None
    A = np.stack([xs, ys, np.ones_like(xs)], axis=1).astype(np.float64)
    z = depth[ys, xs].astype(np.float64)
    coef, *_ = np.linalg.lstsq(A, z, rcond=None)
    return coef


def grow_face(depth, seed, tol_mm=10.0, window=81):
    """Grow the seed (often just a rim of the top face) into the whole face.

    The foreground test compares each pixel with its 101 px neighbourhood, so on a 5 cm block
    the *interior* of the top face is not triggered and only a crescent along the edge lights
    up. That crescent is the nearest part of the object, which biases everything downstream:
    region-growing over depths within tol_mm of the seed's median restores the full face.
    """
    import cv2
    if seed is None or seed.sum() < 200:
        return None
    coef = fit_plane(depth, seed)
    near = cv2.dilate(seed.astype(np.uint8), np.ones((window, window), np.uint8)).astype(bool)
    if coef is not None:
        # distance to the fitted plane instead of a flat depth window: the side face is a
        # different plane, so it stays out even where it is within tol_mm of the top edge
        h, w = depth.shape
        yy, xx = np.mgrid[0:h, 0:w]
        pred = coef[0] * xx + coef[1] * yy + coef[2]
        cand = ((np.abs(depth - pred) < tol_mm / 1000.0) & near & (depth > 0.15)).astype(np.uint8)
    else:
        d0 = float(np.median(depth[seed]))
        cand = ((np.abs(depth - d0) < tol_mm / 1000.0) & near & (depth > 0.15)).astype(np.uint8)
    cand = cv2.morphologyEx(cand, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    n, lab, stats, _ = cv2.connectedComponentsWithStats(cand, 8)
    if n <= 1:
        return seed
    i = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    return lab == i


def height_band(depth, mask, band_near=BAND_NEAR, band_far=BAND_FAR,
                ring_in=20, ring_out=90, exclude=None):
    """(object depth, raw height in m, table depth, table pixel count).

    The table sample is an ANNULUS around the object (ring_in..ring_out px), not the whole
    frame: the table tilts away from the camera, so including the near strip at the bottom of
    the image drags the estimate closer and flattens the height (measured 35.9 mm instead of
    40 mm on a 40 mm block; a 20-120 px ring reads 40.0 mm).
    """
    import cv2
    mask = grow_face(depth, refine_by_depth(depth, mask))
    if mask is None:
        return None
    d_obj = float(np.median(depth[mask]))
    u8 = mask.astype(np.uint8)
    inner = cv2.dilate(u8, np.ones((2 * ring_in + 1,) * 2, np.uint8)).astype(bool)
    outer = cv2.dilate(u8, np.ones((2 * ring_out + 1,) * 2, np.uint8)).astype(bool)
    band = (depth > d_obj + band_near) & (depth < d_obj + band_far) & outer & ~inner
    if exclude is not None:
        band &= ~exclude
    if band.sum() < 300:
        return None
    d_tab = float(np.median(depth[band]))
    return d_obj, d_tab - d_obj, d_tab, int(band.sum())


def load_calib(path=CALIB_PATH):
    if path.exists():
        return json.loads(path.read_text())
    return {'points': [], 'k': 0.0, 'b': 0.0, 'note': 'bias_mm = k*depth_m + b'}


def save_calib(cal, path=CALIB_PATH):
    """Fit bias(depth) only when the data supports a slope; otherwise use a constant.

    With 30-40 mm objects the readings scatter by ~±4 mm, which is the same size as any real
    depth trend, so a two-point line was extrapolating noise. Rule: need >= 3 points AND a
    linear fit that beats a constant by a clear margin, else k=0 and b=median(bias).
    """
    pts = cal['points']
    if not pts:
        cal['k'], cal['b'] = 0.0, 0.0
    else:
        d = np.array([p['depth'] for p in pts])
        bias = np.array([p['bias_mm'] for p in pts])
        b_const = float(np.median(bias))
        r_const = float(np.abs(bias - b_const).mean())
        cal['k'], cal['b'] = 0.0, b_const
        cal['fit'] = 'constant'
        if len(pts) >= 3 and np.ptp(d) > 0.05:
            k, b = np.polyfit(d, bias, 1)
            r_line = float(np.abs(bias - (k * d + b)).mean())
            cal.update(k=float(k), b=float(b), fit=f'line (residual {r_line:.1f} mm '
                                                   f'vs constant {r_const:.1f} mm)')
            if r_line > 0.6 * r_const:
                cal.update(k=0.0, b=b_const, fit=f'constant (line did not help: '
                                                 f'{r_line:.1f} vs {r_const:.1f} mm)')
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(cal, indent=2, ensure_ascii=False))
    return cal


def corrected(raw_m, depth_m, cal):
    bias = cal.get('k', 0.0) * depth_m + cal.get('b', 0.0)
    return (raw_m * 1000.0 - bias) / 1000.0, bias


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--color', choices=sorted(COLORS), help='用实测颜色预设选物体')
    ap.add_argument('--fg', action='store_true', help='深度前景（免颜色，取最大块）')
    ap.add_argument('--no-fallback', action='store_true',
                    help='颜色掩码太小时不要退回深度前景')
    ap.add_argument('--frames', type=int, default=5)
    ap.add_argument('--calibrate', action='store_true', help='把这次测量记成标定点')
    ap.add_argument('--known-mm', type=float, help='标定物体的真实高度（mm）')
    ap.add_argument('--label', default='', help='标定点备注（物体名）')
    ap.add_argument('--json', action='store_true')
    ap.add_argument('--save-overlay', type=Path, metavar='PATH',
                    help='存一张掩码/桌面叠加图，标定前先看一眼测的是不是那个物体')
    ap.add_argument('--drop-label', metavar='LABEL', help='删掉一个错误的标定点')
    ap.add_argument('--force', action='store_true', help='偏差离谱也照样写入标定点')
    args = ap.parse_args()

    if args.drop_label:
        cal_drop = load_calib()
        keep = [p for p in cal_drop['points'] if p['label'] != args.drop_label]
        if len(keep) == len(cal_drop['points']):
            raise SystemExit(f'没有这个标定点：{args.drop_label}')
        cal_drop['points'] = keep
        cal_drop = save_calib(cal_drop)
        print(f'已删除 {args.drop_label}；现在 {len(keep)} 点，k={cal_drop["k"]:.1f} '
              f'b={cal_drop["b"]:+.1f}（{cal_drop.get("fit")}）')
        return

    # the D435i driver runs on domain 100 (start_d435i_domain100.sh). Without this the node
    # subscribes on domain 0, hears nothing, and every grab_once just burns its 8 s timeout --
    # which looks like a hang, so default it here instead of relying on the caller's shell.
    os.environ.setdefault('ROS_DOMAIN_ID', '100')
    if not args.color and not args.fg:
        raise SystemExit('给一个选择器：--color <预设> 或 --fg')
    if args.calibrate and not args.known_mm:
        raise SystemExit('--calibrate 需要 --known-mm <真实高度>')
    import rclpy
    rclpy.init()
    node = rclpy.create_node('measure_height')
    cal = load_calib()
    rows = []
    used_fg = []
    try:
        for n_frame in range(args.frames):
            print(f'  取帧 {n_frame + 1}/{args.frames}', end='\r', flush=True)
            rgb = grab_once(node, COLOR_TOPIC, 'rgb')
            depth = grab_once(node, DEPTH_TOPIC, 'depth')
            if rgb is None or depth is None:
                if n_frame == 0:
                    raise SystemExit(
                        '收不到 D435i 图像。检查：\n'
                        '  1) driver 起了吗： bash /ws/docs/真机/tmp/commands/start_d435i_domain100.sh\n'
                        '  2) ROS_DOMAIN_ID 是否为 100（本脚本已默认设 100，可 env 覆盖）\n'
                        '  3) 话题在不在： ros2 topic list | grep camera')
                continue
            depth = np.asarray(depth, np.float32)
            last = (rgb, depth)
            if args.fg:
                import cv2
                arm = cv2.dilate(dark_mask(rgb, depth).astype(np.uint8),
                                 np.ones((15, 15), np.uint8)).astype(bool)
                mask = mask_foreground(depth, exclude=arm)
            else:
                mask = mask_color(rgb, args.color)
                if not args.no_fallback and (mask is None or mask.sum() < 800):
                    # the block may be half-occluded by the arm; depth foreground still finds it
                    import cv2
                    arm = cv2.dilate(dark_mask(rgb, depth).astype(np.uint8),
                                     np.ones((15, 15), np.uint8)).astype(bool)
                    mask = mask_foreground(depth, exclude=arm)
                    used_fg.append(True)
            arm = None
            if args.fg or arm_mask is None:
                import cv2 as _cv2
                arm = _cv2.dilate(dark_mask(rgb, depth).astype(np.uint8),
                                  np.ones((25, 25), np.uint8)).astype(bool)
            grown = grow_face(depth, refine_by_depth(depth, mask))
            r = height_band(depth, mask, exclude=arm)
            if r is None:
                continue
            if args.save_overlay:
                import cv2
                over = rgb.copy()
                if grown is not None:
                    over[grown] = (over[grown] * 0.35 + np.array([0, 255, 0]) * 0.65).astype(np.uint8)
                d_obj = r[0]
                inner = cv2.dilate(grown.astype(np.uint8),
                                   np.ones((2 * 20 + 1,) * 2, np.uint8)).astype(bool)
                outer = cv2.dilate(grown.astype(np.uint8),
                                   np.ones((2 * 90 + 1,) * 2, np.uint8)).astype(bool)
                band = ((depth > d_obj + BAND_NEAR) & (depth < d_obj + BAND_FAR)
                        & outer & ~inner)
                if arm is not None:
                    band &= ~arm
                over[band] = (over[band] * 0.45 + np.array([255, 0, 0]) * 0.55).astype(np.uint8)
                args.save_overlay.parent.mkdir(parents=True, exist_ok=True)
                cv2.imwrite(str(args.save_overlay), over[:, :, ::-1])
            d_obj, h_raw, d_tab, n = r
            h_corr, bias = corrected(h_raw, d_obj, cal)
            rows.append(dict(d_obj=d_obj, d_tab=d_tab, h_raw_mm=h_raw * 1000,
                             h_mm=h_corr * 1000, bias_mm=bias, px=int(mask.sum()),
                             band_px=n))
    finally:
        node.destroy_node()
        rclpy.shutdown()

    if not rows:
        raise SystemExit('没测到：检查物体是否在画面内、深度是否有效（driver 起了吗）')

    h = np.array([r['h_mm'] for r in rows])
    d = np.array([r['d_obj'] for r in rows])
    out = dict(frames=len(rows), depth_m=float(d.mean()), depth_std_mm=float(d.std() * 1000),
               height_mm=float(h.mean()), height_std_mm=float(h.std()),
               raw_mm=float(np.mean([r['h_raw_mm'] for r in rows])),
               bias_mm=float(np.mean([r['bias_mm'] for r in rows])),
               calib_used=bool(cal['points']), close_z_mm=float(max(6.0, 0.35 * h.mean())),
               fell_back_to_fg=bool(used_fg))

    if args.calibrate:
        bias_now = float(out['raw_mm'] - args.known_mm)   # raw runs HIGH by this much
        prev = [p['bias_mm'] for p in cal['points'] if p['label'] != args.label]
        if prev and not args.force:
            import statistics as st
            med = st.median(prev)
            if abs(bias_now - med) > 8.0:
                raise SystemExit(
                    f'拒绝写入：这次偏差 {bias_now:+.1f} mm，已有标定点中位 {med:+.1f} mm，'
                    f'差 {abs(bias_now - med):.1f} mm。\n'
                    f'  常见原因：测到的不是那个物体（夹爪挡了、物体不在前景里），'
                    f'或 --known-mm 写错。\n'
                    f'  先加 --save-overlay /tmp/x.jpg 看一眼叠加图；确实要写就加 --force。')
        cal['points'] = [p for p in cal['points'] if p['label'] != args.label] + [
            dict(label=args.label or f'calib_{len(cal["points"])}',
                 depth=round(out['depth_m'], 4),
                 known_mm=float(args.known_mm),
                 raw_mm=round(out['raw_mm'], 2),
                 bias_mm=round(bias_now, 2))]
        cal = save_calib(cal)
        out['calibrated'] = dict(bias_mm=round(bias_now, 2), k=round(cal['k'], 1),
                                 b=round(cal['b'], 2), points=len(cal['points']),
                                 fit=cal.get('fit', ''))

    if args.json:
        print(json.dumps(out, ensure_ascii=False, indent=2))
        return
    print(f'帧数 {out["frames"]}   物体深度 {out["depth_m"]:.4f} m (σ {out["depth_std_mm"]:.1f} mm)')
    print(f'原始高度 {out["raw_mm"]:5.1f} mm   扣偏差 {out["bias_mm"]:+5.1f} mm'
          f'   → 高度 {out["height_mm"]:5.1f} ± {out["height_std_mm"]:.1f} mm')
    print(f'建议闭爪高度：桌面 + {out["close_z_mm"]:.0f} mm'
          + ('   （颜色掩码过小，已退回深度前景）' if used_fg else ''))
    if args.calibrate:
        c = out['calibrated']
        print(f'标定拟合：k={c["k"]:.1f} mm/m  b={c["b"]:+.1f} mm  （{c["fit"]}）')
        print(f'已写 {CALIB_PATH.name}：偏差 {c["bias_mm"]:+.1f} mm，'
              f'k={c["k"]:.1f} mm/m b={c["b"]:+.1f} mm，共 {c["points"]} 个标定点')


if __name__ == '__main__':
    main()
