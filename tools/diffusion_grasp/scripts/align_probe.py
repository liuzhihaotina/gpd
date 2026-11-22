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
    """Lowest pixel of the largest dark blob on the left half — the fingertips."""
    import cv2
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    V, S = hsv[..., 2], hsv[..., 1]
    m = ((V < 75) & (S < 110) & (depth > 0.12) & (depth < 0.55)).astype(np.uint8)
    m[:, int(m.shape[1] * 0.60):] = 0
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    n, lab, stats, cents = cv2.connectedComponentsWithStats(m, 8)
    cand = [i for i in range(1, n) if stats[i, cv2.CC_STAT_AREA] > 800]
    if not cand:
        return None
    if near_uv is not None:
        # the gripper sits ABOVE the object in the image; the base is a big dark blob at the
        # bottom-left, so "closest to the object" alone can win by accident
        tu, tv = near_uv[0], near_uv[1] - 120
        i = min(cand, key=lambda k: (cents[k][0] - tu) ** 2 + (cents[k][1] - tv) ** 2)
    else:
        i = max(cand, key=lambda k: stats[k, cv2.CC_STAT_AREA])
    ys, xs = np.nonzero(lab == i)
    k = int(np.argmax(ys))
    tip = (float(xs[k]), float(ys[k]))
    patch = (lab == i)
    d = float(np.median(depth[patch])) if patch.sum() > 50 else None
    return dict(u=tip[0], v=tip[1], depth=d, area=int(stats[i, cv2.CC_STAT_AREA]),
                centroid=(float(cents[i][0]), float(cents[i][1])))


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--save', type=Path, help='write an overlay image here')
    ap.add_argument('--json', action='store_true')
    ap.add_argument('--max-mm', type=float, default=25.0, help='tolerance printed as OK/FAIL')
    ap.add_argument('--object-uv', default=None,
                    help='manual object pixel "u,v" (skips detection - use when the scene has '
                         'several blue things and the auto detector picks the arm)')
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

    if k is None:
        raise SystemExit('读不到 camera_info（driver 起了吗）')
    fx = k[0]

    import cv2
    dark = dark_mask(rgb, depth)
    # the arm itself is a depth-foreground blob too; drop anything wearing dark paint
    near_dark = cv2.dilate(dark.astype(np.uint8), np.ones((15, 15), np.uint8)).astype(bool)
    if args.object_uv:
        ou, ov = (float(v) for v in args.object_uv.split(','))
        rad = 12
        yy, xx = np.mgrid[0:depth.shape[0], 0:depth.shape[1]]
        obj_mask = ((xx - ou) ** 2 + (yy - ov) ** 2) <= rad * rad
        od = float(np.median(depth[obj_mask])) if obj_mask.sum() > 20 else None
        if od is None or od <= 0.05:
            raise SystemExit(f'--object-uv {args.object_uv} 附近没有有效深度')
        ys, xs = np.nonzero(obj_mask)
        g = gripper_tip(rgb, depth, near_uv=(ou, ov))
        if g is None:
            raise SystemExit('没找到夹爪（左侧暗色块）；把机械臂放进画面再试')
        gn = g['depth'] or od
        fx, fy, cx, cy = k
        p_obj = np.array([(ou - cx) * od / fx, (ov - cy) * od / fy, od])
        p_tip = np.array([(g['u'] - cx) * gn / fx, (g['v'] - cy) * gn / fy, gn])
        dxyz = (p_tip - p_obj) * 1000.0
        du_mm, dv_mm = float(dxyz[0]), float(dxyz[1])
        lat = float(np.hypot(du_mm, dv_mm))
        print(f'物体(手动) ({ou:6.1f},{ov:6.1f})  深度 {od:.3f} m')
        print(f'夹爪尖 ({g["u"]:6.1f},{g["v"]:6.1f})  深度 {gn:.3f} m')
        print(f'偏差   Δu {du_mm:+6.1f} mm  Δv {dv_mm:+6.1f} mm  |横向| {lat:5.1f} mm'
              f'  →  {"对准" if lat <= args.max_mm else "未对准"}（阈值 {args.max_mm:.0f} mm）')
        if args.save:
            over = rgb.copy()
            cv2.circle(over, (int(ou), int(ov)), 12, (0, 255, 0), 2)
            cv2.drawMarker(over, (int(g['u']), int(g['v'])), (255, 0, 255),
                           cv2.MARKER_TILTED_CROSS, 24, 2)
            cv2.line(over, (int(g['u']), int(g['v'])), (int(ou), int(ov)), (255, 255, 0), 2)
            cv2.putText(over, f'lat {lat:.0f} mm', (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0,
                        (255, 255, 0), 2)
            args.save.parent.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(args.save), over[:, :, ::-1])
            print(f'叠加图 {args.save}')
        return

    # 2026-11-22: without this the probe latched onto the arm shoulder and reported a
    # flattering 12 mm while the gripper was actually 10 cm off the blue cube. The arm body
    # is bright blue (H~100) so drop it by hue as well as by depth adjacency.
    if args.object_uv:
        ou, ov = (float(v) for v in args.object_uv.split(','))
        rad = 12
        yy, xx = np.mgrid[0:depth.shape[0], 0:depth.shape[1]]
        obj_mask = ((xx - ou) ** 2 + (yy - ov) ** 2) <= rad * rad
        od = float(np.median(depth[obj_mask])) if obj_mask.sum() > 20 else None
        if od is None or od <= 0.05:
            raise SystemExit(f'--object-uv {args.object_uv} 附近没有有效深度')
        ys, xs = np.nonzero(obj_mask)
        g = gripper_tip(rgb, depth, near_uv=(ou, ov))
        if g is None:
            raise SystemExit('没找到夹爪（左侧暗色块）；把机械臂放进画面再试')
        gn = g['depth'] or od
        fx, fy, cx, cy = k
        p_obj = np.array([(ou - cx) * od / fx, (ov - cy) * od / fy, od])
        p_tip = np.array([(g['u'] - cx) * gn / fx, (g['v'] - cy) * gn / fy, gn])
        dxyz = (p_tip - p_obj) * 1000.0
        du_mm, dv_mm = float(dxyz[0]), float(dxyz[1])
        lat = float(np.hypot(du_mm, dv_mm))
        print(f'物体(手动) ({ou:6.1f},{ov:6.1f})  深度 {od:.3f} m')
        print(f'夹爪尖 ({g["u"]:6.1f},{g["v"]:6.1f})  深度 {gn:.3f} m')
        print(f'偏差   Δu {du_mm:+6.1f} mm  Δv {dv_mm:+6.1f} mm  |横向| {lat:5.1f} mm'
              f'  →  {"对准" if lat <= args.max_mm else "未对准"}（阈值 {args.max_mm:.0f} mm）')
        if args.save:
            over = rgb.copy()
            cv2.circle(over, (int(ou), int(ov)), 12, (0, 255, 0), 2)
            cv2.drawMarker(over, (int(g['u']), int(g['v'])), (255, 0, 255),
                           cv2.MARKER_TILTED_CROSS, 24, 2)
            cv2.line(over, (int(g['u']), int(g['v'])), (int(ou), int(ov)), (255, 255, 0), 2)
            cv2.putText(over, f'lat {lat:.0f} mm', (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0,
                        (255, 255, 0), 2)
            args.save.parent.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(args.save), over[:, :, ::-1])
            print(f'叠加图 {args.save}')
        return

    # 2026-11-22: without this the probe latched onto the arm shoulder and reported a
    # flattering 12 mm while the gripper was actually 10 cm off the blue cube.
    # Try blue-colour detection first (the arm is the same hue, so require the blob to sit
    # in the right-bottom quadrant and to be roughly square); fall back to depth foreground.
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    HH = hsv[..., 0].astype(np.int16) * 2
    # 2026-11-22: the "blue" cube is actually cyan (H≈194°). H 90-130 misses it entirely.
    cand = ((HH > 165) & (HH < 225) & (hsv[..., 1] > 90) & (hsv[..., 2] > 80)).astype(np.uint8)
    cand = cv2.morphologyEx(cand, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    h, w = depth.shape
    cand[: int(h * 0.55), :] = 0          # the arm's cyan parts sit above the table
    cand[:, : int(w * 0.50)] = 0
    nb, labb, stb, ctb = cv2.connectedComponentsWithStats(cand, 8)
    pick = None
    for i in range(1, nb):
        a = stb[i, cv2.CC_STAT_AREA]
        bw = stb[i, cv2.CC_STAT_WIDTH]; bh = stb[i, cv2.CC_STAT_HEIGHT]
        if a < 1500 or bh == 0:
            continue
        if 0.75 <= bw / bh <= 1.35:        # a cube face is near-square; limbs are not
            pick = i
            break
    if pick is not None:
        obj_mask = labb == pick
    else:
        obj_mask = refine_by_depth(depth, mask_foreground(depth, min_area=200,
                                                          exclude=near_dark))
    obj_mask = refine_by_depth(depth, obj_mask)
    if obj_mask is None:
        raise SystemExit('没找到物体前景（是不是被夹爪挡住了，或画面里没有物体）')
    import cv2
    ys, xs = np.nonzero(obj_mask)
    ou, ov = float(xs.mean()), float(ys.mean())
    od = float(np.median(depth[obj_mask]))

    g = gripper_tip(rgb, depth, near_uv=(ou, ov))
    if g is None:
        raise SystemExit('没找到夹爪（左侧暗色块）；把机械臂放进画面再试')

    gn = g['depth'] or od
    du_px, dv_px = ou - g['u'], ov - g['v']
    fy, cx, cy = k[1], k[2], k[3]

    def to_cam(u, v, d):
        # back-project with the camera's own intrinsics: no plane, no hand-eye calibration
        return np.array([(u - cx) * d / fx, (v - cy) * d / fy, d])

    p_obj = to_cam(ou, ov, od)
    p_tip = to_cam(g['u'], g['v'], gn)
    dxyz = (p_tip - p_obj) * 1000.0          # mm in CAMERA axes
    du_mm, dv_mm = float(dxyz[0]), float(dxyz[1])
    lat = float(np.hypot(du_mm, dv_mm))

    out = dict(fx=round(fx, 1), object=dict(u=round(ou, 1), v=round(ov, 1), depth=round(od, 4)),
               gripper=dict(u=round(g['u'], 1), v=round(g['v'], 1),
                            depth=None if gn is None else round(gn, 4)),
               delta_px=dict(u=round(du_px, 1), v=round(dv_px, 1)),
               delta_mm=dict(u=round(du_mm, 1), v=round(dv_mm, 1), lateral=round(lat, 1),
                             above_object=round(-float(dxyz[1]), 1),
                             depth=round(float(dxyz[2]), 1)),
               ok=bool(lat <= args.max_mm))

    if args.save:
        over = rgb.copy()
        over[obj_mask] = (over[obj_mask] * 0.4 + np.array([0, 255, 0]) * 0.6).astype(np.uint8)
        cv2.drawMarker(over, (int(ou), int(ov)), (0, 255, 0), cv2.MARKER_CROSS, 24, 2)
        cv2.drawMarker(over, (int(g['u']), int(g['v'])), (255, 0, 255), cv2.MARKER_TILTED_CROSS, 24, 2)
        cv2.line(over, (int(g['u']), int(g['v'])), (int(ou), int(ov)), (255, 255, 0), 2)
        cv2.putText(over, f'lat {lat:.0f} mm', (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0,
                    (255, 255, 0), 2)
        args.save.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(args.save), over[:, :, ::-1])

    if args.json:
        print(json.dumps(out, ensure_ascii=False, indent=2))
        return
    print(f'物体   ({ou:6.1f},{ov:6.1f})  深度 {od:.3f} m')
    print(f'夹爪尖 ({g["u"]:6.1f},{g["v"]:6.1f})  深度 {gn:.3f} m' if gn else
          f'夹爪尖 ({g["u"]:6.1f},{g["v"]:6.1f})')
    print(f'偏差   Δu {du_mm:+6.1f} mm  Δv {dv_mm:+6.1f} mm  |横向| {lat:5.1f} mm'
          f'  →  {"对准" if out["ok"] else "未对准"}（阈值 {args.max_mm:.0f} mm）')
    print(f'相机坐标  夹爪比物体顶面高 {-float(dxyz[1]):+6.1f} mm，'
          f'深 {float(dxyz[2]):+6.1f} mm（正值=更靠近相机）')
    if args.save:
        print(f'叠加图 {args.save}')


if __name__ == '__main__':
    main()
