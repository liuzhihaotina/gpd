#!/usr/bin/env python3
"""Read-only D435i RGB/aligned-depth/point-cloud perception audit.

Expected RealSense ROS topics:
  /camera/camera/color/image_raw
  /camera/camera/color/camera_info
  /camera/camera/aligned_depth_to_color/image_raw
  /camera/camera/aligned_depth_to_color/camera_info
  /camera/camera/depth/color/points

No robot or camera parameter commands are issued.
"""
import argparse
import json
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
import sensor_msgs_py.point_cloud2 as point_cloud2


def rgb_array(msg):
    if msg.encoding not in ('rgb8', 'bgr8'):
        raise ValueError(f'RGB encoding={msg.encoding}')
    a = np.ndarray((msg.height, msg.width, 3), np.uint8,
                   buffer=msg.data, strides=(msg.step, 3, 1)).copy()
    return a[:, :, ::-1] if msg.encoding == 'bgr8' else a


def depth_array(msg):
    if msg.encoding not in ('mono16', '16UC1', '32FC1'):
        raise ValueError(f'depth encoding={msg.encoding}')
    if msg.encoding == '32FC1':
        dt = '>f4' if msg.is_bigendian else '<f4'
        return np.ndarray((msg.height, msg.width), dt, buffer=msg.data,
                          strides=(msg.step, 4)).copy()
    dt = '>u2' if msg.is_bigendian else '<u2'
    return np.ndarray((msg.height, msg.width), dt, buffer=msg.data,
                      strides=(msg.step, 2)).copy().astype(np.float32) / 1000.0


def red_component(rgb):
    r, g, b = rgb.astype(np.float32).transpose(2, 0, 1)
    seed = (r > 90) & (r > 1.35 * g) & (r > 1.35 * b) & ((r - g) > 25)
    seen = np.zeros(seed.shape, bool)
    best = []
    h, w = seed.shape
    for sy, sx in zip(*np.where(seed)):
        if seen[sy, sx]:
            continue
        stack = [(int(sy), int(sx))]
        seen[sy, sx] = True
        component = []
        while stack:
            y, x = stack.pop()
            component.append((y, x))
            for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                ny, nx = y + dy, x + dx
                if (0 <= ny < h and 0 <= nx < w and seed[ny, nx]
                        and not seen[ny, nx]):
                    seen[ny, nx] = True
                    stack.append((ny, nx))
        if len(component) > len(best):
            best = component
    mask = np.zeros(seed.shape, bool)
    if best:
        yy, xx = np.asarray(best).T
        mask[yy, xx] = True
    return mask


def cloud_xyz(msg):
    p = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'),
                                        skip_nans=False)
    p = np.asarray(p, dtype=np.float64).reshape(-1, 3)
    return p[np.isfinite(p).all(axis=1)]


def stamp(msg):
    return (msg.header.stamp.sec, msg.header.stamp.nanosec)


def fit_support_plane(depth, K, roi, seed=17):
    x0, y0, x1, y1 = roi
    yy, xx = np.indices(depth.shape)
    valid = np.isfinite(depth) & (depth > 0)
    region = valid & (xx >= x0) & (xx <= x1) & (yy >= y0) & (yy <= y1)
    z = depth[region]
    x = (xx[region] - K[0, 2]) * z / K[0, 0]
    y = (yy[region] - K[1, 2]) * z / K[1, 1]
    points = np.column_stack((x, y, z))
    if len(points) < 100:
        raise ValueError(f'too few support points in ROI: {len(points)}')
    rng = np.random.default_rng(seed)
    sample = points[rng.choice(len(points), min(len(points), 30000), replace=False)]
    best = None
    best_count = -1
    for _ in range(400):
        q = sample[rng.choice(len(sample), 3, replace=False)]
        normal = np.cross(q[1] - q[0], q[2] - q[0])
        norm = np.linalg.norm(normal)
        if norm < 1e-9:
            continue
        normal /= norm
        d = -float(normal @ q[0])
        count = int((np.abs(sample @ normal + d) < 0.004).sum())
        if count > best_count:
            best, best_count = (normal, d), count
    if best is None:
        raise ValueError('support plane RANSAC failed')
    normal, d = best
    inliers = np.abs(points @ normal + d) < 0.004
    center = points[inliers].mean(axis=0)
    _, _, vh = np.linalg.svd(points[inliers] - center, full_matrices=False)
    normal = vh[-1]
    normal /= np.linalg.norm(normal)
    d = -float(normal @ center)
    if normal[2] < 0:
        normal, d = -normal, -d
    residuals = points[inliers] @ normal + d
    return normal, d, inliers, residuals


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--output-dir', required=True, type=Path)
    ap.add_argument('--frames', type=int, default=8)
    ap.add_argument('--timeout', type=float, default=30)
    ap.add_argument('--support-roi', nargs=4, type=int, metavar=('X0', 'Y0', 'X1', 'Y1'),
                    help='table ROI in native RGB/depth pixels; no object-height prior')
    args = ap.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    node = rclpy.create_node('d435i_depth_audit')
    cache = {k: {} for k in ('rgb', 'depth', 'cloud')}
    info = {}
    rows = []
    errors = []
    used = set()

    def callback(key):
        def receive(msg):
            s = stamp(msg)
            cache[key][s] = msg
            while len(cache[key]) > 16:
                del cache[key][next(iter(cache[key]))]
        return receive

    topics = (
        ('rgb', Image, '/camera/camera/color/image_raw'),
        ('depth', Image, '/camera/camera/aligned_depth_to_color/image_raw'),
        ('cloud', PointCloud2, '/camera/camera/depth/color/points'),
    )
    for key, typ, topic in topics:
        node.create_subscription(typ, topic, callback(key), qos_profile_sensor_data)
    for key, topic in (
        ('rgb_info', '/camera/camera/color/camera_info'),
        ('depth_info', '/camera/camera/aligned_depth_to_color/camera_info'),
    ):
        node.create_subscription(CameraInfo, topic,
                                 lambda msg, key=key: info.update({key: msg}),
                                 qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + args.timeout
        while time.monotonic() < deadline and len(rows) < args.frames:
            rclpy.spin_once(node, timeout_sec=0.05)
            if not all(cache[k] for k in cache) or len(info) < 2:
                continue
            common = set.intersection(*(set(v) for v in cache.values())) - used
            if not common:
                continue
            s = max(common)
            used.add(s)
            try:
                rgb = rgb_array(cache['rgb'][s])
                depth = depth_array(cache['depth'][s])
                cloud = cloud_xyz(cache['cloud'][s])
                mask = red_component(rgb)
                valid = np.isfinite(depth) & (depth > 0)
                if depth.shape != mask.shape:
                    raise ValueError(f'RGB/depth shape mismatch {rgb.shape} {depth.shape}')
                yy, xx = np.where(mask)
                if len(xx) < 5:
                    raise ValueError('red component missing')
                row = {
                    'stamp': list(s),
                    'rgb_shape': list(rgb.shape),
                    'depth_shape': list(depth.shape),
                    'cloud_points_finite': int(len(cloud)),
                    'red_pixels': int(mask.sum()),
                    'red_center_px': [float(xx.mean()), float(yy.mean())],
                    'red_bbox_xyxy_px': [int(xx.min()), int(yy.min()),
                                         int(xx.max()), int(yy.max())],
                    'depth_valid_total_fraction': float(valid.mean()),
                    'depth_valid_red_fraction': float(valid[mask].mean()),
                    'red_depth_percentiles_m': (
                        np.percentile(depth[mask & valid], [0, 10, 50, 90, 100]).tolist()
                        if (mask & valid).any() else []),
                    'cloud_z_percentiles_m': (
                        np.percentile(cloud[:, 2], [0, 10, 50, 90, 100]).tolist()
                        if len(cloud) else []),
                    'header_stamps_equal': (
                        stamp(cache['rgb'][s]) == stamp(cache['depth'][s])
                        == stamp(cache['cloud'][s])),
                }
                if args.support_roi is not None:
                    roi = [int(v) for v in args.support_roi]
                    K = np.asarray(info['rgb_info'].k, dtype=float).reshape(3, 3)
                    normal, plane_d, inliers, residuals = fit_support_plane(
                        depth, K, roi, seed=17 + len(rows))
                    yy2, xx2 = np.indices(depth.shape)
                    support_valid = np.isfinite(depth) & (depth > 0)
                    red_points = mask & support_valid
                    z = depth[red_points]
                    px = (xx2[red_points] - K[0, 2]) * z / K[0, 0]
                    py = (yy2[red_points] - K[1, 2]) * z / K[1, 1]
                    red_xyz = np.column_stack((px, py, z))
                    separation = red_xyz @ normal + plane_d
                    # Plane normal sign is arbitrary. Orient it toward the
                    # detected red surface so separation is positive for the
                    # object side; this is not an object-height estimate.
                    if len(separation) and float(np.median(separation)) < 0:
                        normal = -normal
                        plane_d = -plane_d
                        separation = -separation
                    row.update({
                        'support_roi_xyxy_px': roi,
                        'support_roi_points': int(len(inliers)),
                        'support_roi_inliers': int(inliers.sum()),
                        'support_plane_rms_mm': float(
                            np.sqrt(np.mean(residuals ** 2)) * 1000),
                        'support_plane_normal_camera': normal.tolist(),
                        'red_support_separation_mm_percentiles': np.percentile(
                            separation * 1000, [0, 10, 50, 90, 100]).tolist()
                            if len(separation) else [],
                        'red_points_above_support_5mm': int(
                            (separation > 0.005).sum()),
                        'height_estimation_run': False,
                    })
                rows.append(row)
                if len(rows) == 1:
                    np.savez_compressed(args.output_dir / 'synchronized_frame.npz',
                                        rgb=rgb, depth_m=depth, cloud_xyz=cloud,
                                        red_mask=mask)
                print(json.dumps(row), flush=True)
            except Exception as exc:
                errors.append(f'{type(exc).__name__}: {exc}')
    finally:
        node.destroy_node()
        rclpy.shutdown()
    result = {
        'schema': 'd435i-depth-audit-v1',
        'topics': {k: t for k, _, t in topics},
        'camera_info': {
            k: {'width': int(v.width), 'height': int(v.height),
                'frame_id': v.header.frame_id, 'K': list(v.k), 'D': list(v.d)}
            for k, v in info.items()},
        'frames_requested': args.frames,
        'frames_collected': len(rows),
        'samples': rows,
        'errors': errors,
        'execution_ready': False,
        'object_height_prior_used': False,
        'servo_command_sent': False,
    }
    (args.output_dir / 'report.json').write_text(json.dumps(result, indent=2) + '\n')
    return 0 if len(rows) == args.frames and not errors else 2


if __name__ == '__main__':
    raise SystemExit(main())
