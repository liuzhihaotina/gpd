#!/usr/bin/env python3
"""Where is the object vs where is the gripper, in the D435i's own pixels?

    python3 scripts/align_probe.py                      # one frame, print + overlay
    python3 scripts/align_probe.py --save data/align.jpg --json

Both landmarks are found in the SAME image, so no camera->robot calibration is involved:
  object  = depth foreground blob (the same trick measure_height.py uses, no colour preset)
  gripper = the dark blob on the left of the frame; its lowest pixel is taken as the tip

The millimetre conversion uses the camera's own fx (from camera_info), i.e. distance in mm =
pixels * depth / fx. That is a per-landmark approximation (the two are at different depths),
so read the numbers as "how far off, roughly", not as a metrology result.

Use it as the R1 diagnostic: put an object the model has never seen on the table, get the arm
anywhere above/near it, run this, and see whether the gripper is actually over the object.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from d435i_scene import COLOR_TOPIC, DEPTH_TOPIC, grab_once                  # noqa: E402
from measure_height import dark_mask, mask_foreground, refine_by_depth       # noqa: E402

INFO_TOPIC = '/camera/camera/color/camera_info'


def camera_fx(node, timeout=6.0):
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo
    box = {}
    sub = node.create_subscription(CameraInfo, INFO_TOPIC,
                                   lambda m: box.setdefault('k', (m.k[0], m.k[4], m.k[2], m.k[5])),
                                   qos_profile_sensor_data)
    t0 = time.time()
    while 'k' not in box and time.time() - t0 < timeout:
        import rclpy
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_subscription(sub)
    return box.get('k')          # (fx, fy, cx, cy)


def gripper_tip(rgb, depth, near_uv=None):
    """Lowest dark pixel near the object's column = the fingertips.

    Taking the *blob* failed: the wrist bracket, the fingers and the power-pack bracket merge
    into one connected dark region, and the pick landed on the wrist (2026-11-22, 92 mm out).
    The fingertips are simply the lowest dark pixels in the object's column.
    """
    import cv2
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    V, S = hsv[..., 2], hsv[..., 1]
    m = ((V < 80) & (S < 120) & (depth > 0.10) & (depth < 0.60)).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    if near_uv is not None:
        u0 = int(max(0, near_uv[0] - 160)); u1 = int(min(m.shape[1], near_uv[0] + 160))
        band = np.zeros_like(m)
        band[:, u0:u1] = m[:, u0:u1]
        if band.sum() < 100:                     # nothing near the object: fall back
            band = m
    else:
        band = m
    ys, xs = np.nonzero(band)
    if len(ys) < 100:
        return None
    vmax = ys.max()
    sel = ys >= vmax - 3                          # the lowest few rows = two fingertips
    u = float(xs[sel].mean()); v = float(ys[sel].mean())
    patch = ((np.abs(np.arange(m.shape[1])[None, :] - u) < 12)
             & (np.abs(np.arange(m.shape[0])[:, None] - v) < 12))
    d = float(np.median(depth[patch])) if patch.sum() > 20 else None
    return dict(u=u, v=v, depth=d, area=int(sel.sum()), centroid=(u, v))


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--save', type=Path, help='write an overlay image here')
    ap.add_argument('--json', action='store_true')
    ap.add_argument('--max-mm', type=float, default=25.0, help='tolerance printed as OK/FAIL')
    ap.add_argument('--object-uv', default=None,
                    help='manual object pixel "u,v" (skips detection entirely)')
    args = ap.parse_args()

    os.environ.setdefault('ROS_DOMAIN_ID', '100')      # driver lives on domain 100
    import rclpy
    rclpy.init()
    node = rclpy.create_node('align_probe')
    try:
        k = camera_fx(node)
        rgb = grab_once(node, COLOR_TOPIC, 'rgb')
        depth = np.asarray(grab_once(node, DEPTH_TOPIC, 'depth'), np.float32)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if k is None or rgb is None or depth is None:
        raise SystemExit('收不到 D435i 数据：driver 起了吗（start_d435i_domain100.sh）')

    import cv2
    from tip_height import table_line

    fx, fy, cx, cy = k
    h, w = depth.shape

    if args.object_uv:
        ou, ov = (float(v) for v in args.object_uv.split(','))
        yy, xx = np.mgrid[0:h, 0:w]
        obj_mask = ((xx - ou) ** 2 + (yy - ov) ** 2) <= 12 ** 2
        if obj_mask.sum() < 20:
            raise SystemExit('--object-uv 点周围没有像素')
        od = float(np.median(depth[obj_mask]))
    else:
        # Object detection that does NOT depend on colour.
        # The table is a straight line in the camera's side view (Z-Y); a point's height above
        # it is physical. Keep blobs sitting 3-70 mm above that line: the object is there, the
        # arm body is 100+ mm up, the background is behind the table.
        # (2026-11-22: the colour route kept latching onto the arm - first the dark gripper,
        # then the cyan shoulder, then nothing at all for a pink tube. Height is invariant.)
        g_pre = gripper_tip(rgb, depth)          # need the gripper first: pick its object
        line = table_line(depth, k)
        if line is None:
            raise SystemExit('测不到桌面线（相机没看到桌子？）')
        a, b = line[0], line[1]
        yy, xx = np.mgrid[0:h, 0:w]
        Yc = (yy - cy) * depth / fy
        height_mm = -((Yc - (a * depth + b)) / np.sqrt(1 + a * a)) * 1000.0
        cand = ((height_mm > 3) & (height_mm < 70) & (depth > 0.15) & (depth < 0.8)).astype(np.uint8)
        # drop the robot itself: dark plastic, plus anything touching it
        dark = cv2.dilate(dark_mask(rgb, depth).astype(np.uint8),
                          np.ones((21, 21), np.uint8)).astype(bool)
        cand[dark] = 0
        cand = cv2.morphologyEx(cand, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        nb, labb, stb, ctb = cv2.connectedComponentsWithStats(cand, 8)
        order = [i for i in range(1, nb) if stb[i, cv2.CC_STAT_AREA] >= 400]
        if not order:
            biggest = max([int(stb[i, cv2.CC_STAT_AREA]) for i in range(1, nb)] or [0])
            raise SystemExit(f'桌面上方 3-70 mm 没找到物体（最大块 {biggest} px）')
        # several objects can sit on the table (power strip, cables, the target). The one the
        # robot is working on is the one nearest the gripper in the image.
        if g_pre is not None:
            tu, tv = g_pre['u'], g_pre['v']
            i_pick = min(order, key=lambda i: (ctb[i][0] - tu) ** 2 + (ctb[i][1] - tv) ** 2)
        else:
            i_pick = max(order, key=lambda i: stb[i, cv2.CC_STAT_AREA])
        obj_mask = labb == i_pick
        ys, xs = np.nonzero(obj_mask)
        ou, ov = float(xs.mean()), float(ys.mean())
        od = float(np.median(depth[obj_mask]))

    g = gripper_tip(rgb, depth, near_uv=(ou, ov))
    if g is None:
        raise SystemExit('没找到夹爪（暗色块）')

    # For a LONG object the centroid is not the grasp point: a 12 cm tube gripped by its end
    # still reads "63 mm from the centre" while physically being between the fingers
    # (2026-11-23 operator: "if it closed now it would grip"). Use the distance from the
    # fingertip to the NEAREST object pixel, plus whether the tip sits inside the mask.
    ys_o, xs_o = np.nonzero(obj_mask)
    tu, tv = g['u'], g['v']
    d2 = (xs_o - tu) ** 2 + (ys_o - tv) ** 2
    i_near = int(np.argmin(d2))
    near_px = float(np.sqrt(d2[i_near]))
    inside = bool(obj_mask[int(tv), int(tu)]) if (0 <= int(tv) < obj_mask.shape[0]
                                                  and 0 <= int(tu) < obj_mask.shape[1]) else False
    near_mm = near_px * od / fx * 1000.0

    gn = g['depth'] or od
    p_obj = np.array([(ou - cx) * od / fx, (ov - cy) * od / fy, od])
    p_tip = np.array([(g['u'] - cx) * gn / fx, (g['v'] - cy) * gn / fy, gn])
    dxyz = (p_tip - p_obj) * 1000.0
    du_mm, dv_mm = float(dxyz[0]), float(dxyz[1])
    lat = float(np.hypot(du_mm, dv_mm))
    ok = lat <= args.max_mm

    if args.save:
        over = rgb.copy()
        over[obj_mask] = (over[obj_mask] * 0.4 + np.array([0, 255, 0]) * 0.6).astype(np.uint8)
        cv2.drawMarker(over, (int(ou), int(ov)), (0, 255, 0), cv2.MARKER_CROSS, 24, 2)
        cv2.drawMarker(over, (int(g['u']), int(g['v'])), (255, 0, 255),
                       cv2.MARKER_TILTED_CROSS, 24, 2)
        cv2.line(over, (int(g['u']), int(g['v'])), (int(ou), int(ov)), (255, 255, 0), 2)
        cv2.putText(over, f'lat {lat:.0f} mm', (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0,
                    (255, 255, 0), 2)
        args.save.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(args.save), over[:, :, ::-1])

    out = dict(gap_mm=round(near_mm, 1), tip_inside_object=inside,
               object=dict(u=round(ou, 1), v=round(ov, 1), depth=round(od, 4)),
               gripper=dict(u=round(g['u'], 1), v=round(g['v'], 1),
                            depth=None if gn is None else round(gn, 4)),
               delta_mm=dict(u=round(du_mm, 1), v=round(dv_mm, 1), lateral=round(lat, 1)),
               ok=ok)
    if args.json:
        print(json.dumps(out, ensure_ascii=False, indent=2))
        return
    print(f'物体   ({ou:6.1f},{ov:6.1f})  深度 {od:.3f} m')
    print(f'夹爪尖 ({g["u"]:6.1f},{g["v"]:6.1f})  深度 {gn:.3f} m')
    print(f'中心距 Δu {du_mm:+6.1f} mm  Δv {dv_mm:+6.1f} mm  |{lat:5.1f}| mm'
          f'（长条物体看这个会偏大）')
    print(f'指尖到物体最近处 {near_mm:5.1f} mm{"（指尖已在物体上方/内部）" if inside else ""}'
          f'  →  {"对准" if (inside or near_mm <= args.max_mm) else "未对准"}'
          f'（判据：指尖在物体上或 ≤{args.max_mm:.0f} mm）')
    ok = bool(inside or near_mm <= args.max_mm)
    if args.save:
        print(f'叠加图 {args.save}')


if __name__ == '__main__':
    main()
