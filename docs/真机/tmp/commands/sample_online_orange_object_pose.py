#!/usr/bin/env python3
"""Aurora orange RGB-D measurement only, without object size/shape priors.

Visible surface extents are lower bounds, not complete object dimensions.
Silhouette projected onto a measured mid-height plane is only a diagnostic
footprint approximation. No motion publisher, IK, or grasp authorization.
"""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np

HOME = {6: 500, 5: 600, 4: 825, 3: 110, 2: 500, 1: 300}


def largest(mask):
    h, w = mask.shape
    seen = np.zeros_like(mask, bool)
    best = []
    for y, x in zip(*np.where(mask)):
        if seen[y, x]:
            continue
        stack = [(int(y), int(x))]
        seen[y, x] = True
        component = []
        while stack:
            cy, cx = stack.pop()
            component.append((cy, cx))
            for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                ny, nx = cy + dy, cx + dx
                if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not seen[ny, nx]:
                    seen[ny, nx] = True
                    stack.append((ny, nx))
        if len(component) > len(best):
            best = component
    output = np.zeros_like(mask, bool)
    if best:
        y, x = zip(*best)
        output[np.asarray(y), np.asarray(x)] = True
    return output


def orange_mask(rgb):
    r, g, b = np.asarray(rgb, dtype=float).transpose(2, 0, 1)
    return largest((r > 100) & (g > 35) & (b < 150) &
                   (r > 1.12 * g) & (g > 1.10 * b) & ((r - b) > 45))


def fit_plane(points, threshold=0.003, seed=100):
    if len(points) < 1000:
        raise ValueError('too few support cloud points')
    rng = np.random.default_rng(seed)
    sample = points[rng.choice(len(points), min(len(points), 20000), replace=False)]
    best, count = None, 0
    for _ in range(180):
        q = sample[rng.choice(len(sample), 3, replace=False)]
        normal = np.cross(q[1] - q[0], q[2] - q[0])
        norm = np.linalg.norm(normal)
        if norm < 1e-9:
            continue
        normal /= norm
        d = -normal @ q[0]
        selected = np.abs(sample @ normal + d) < threshold
        if selected.sum() > count:
            best, count = selected, int(selected.sum())
    if best is None or count < 1000:
        raise ValueError('support plane RANSAC failed')
    inliers = sample[best]
    center = inliers.mean(0)
    _, _, vh = np.linalg.svd(inliers - center, full_matrices=False)
    normal = vh[-1]
    normal /= np.linalg.norm(normal)
    d = float(-normal @ center)
    # Orient normal away from camera; points on object side have negative sign.
    if d > 0:
        normal, d = -normal, -d
    residual = sample @ normal + d
    inside = np.abs(residual) < threshold
    rms = float(np.sqrt(np.mean(residual[inside] ** 2)))
    fraction = float(inside.mean())
    if rms > 0.002 or fraction < 0.6:
        raise ValueError('dominant support plane quality rejected')
    return normal, d, rms, fraction


def rays(pixels, K, distortion):
    """Invert Brown-Conrady projection; do not mix raw and rectified pixels."""
    pixels = np.asarray(pixels, dtype=float)
    xd = (pixels[:, 0] - K[0, 2]) / K[0, 0]
    yd = (pixels[:, 1] - K[1, 2]) / K[1, 1]
    x, y = xd.copy(), yd.copy()
    k1, k2, p1, p2, k3 = (list(distortion) + [0.0] * 5)[:5]
    for _ in range(12):
        r2 = x*x + y*y
        radial = 1 + k1*r2 + k2*r2*r2 + k3*r2*r2*r2
        x, y = ((xd - 2*p1*x*y - p2*(r2 + 2*x*x)) / radial,
                (yd - p1*(r2 + 2*y*y) - 2*p2*x*y) / radial)
    return np.column_stack((x, y, np.ones(len(x))))


def project(points, K, distortion, width, height):
    valid = np.isfinite(points).all(1) & (points[:, 2] > 0.01)
    u, v = np.full(len(points), -1, int), np.full(len(points), -1, int)
    x, y = points[valid, 0] / points[valid, 2], points[valid, 1] / points[valid, 2]
    k1, k2, p1, p2, k3 = (list(distortion) + [0.0] * 5)[:5]
    r2 = x*x + y*y
    radial = 1 + k1*r2 + k2*r2*r2 + k3*r2*r2*r2
    xd = x*radial + 2*p1*x*y + p2*(r2 + 2*x*x)
    yd = y*radial + p1*(r2 + 2*y*y) + 2*p2*x*y
    u[valid] = np.rint(K[0, 0]*xd + K[0, 2]).astype(int)
    v[valid] = np.rint(K[1, 1]*yd + K[1, 2]).astype(int)
    valid &= (u >= 0) & (u < width) & (v >= 0) & (v < height)
    return u, v, valid


def intersect(pixel_rays, normal, d, height):
    denominator = pixel_rays @ normal
    if np.any(np.abs(denominator) < 1e-8):
        raise ValueError('ray parallel to support plane')
    scale = (-height - d) / denominator
    if not np.isfinite(scale).all() or np.any(scale <= 0):
        raise ValueError('invalid forward plane intersection')
    return pixel_rays * scale[:, None]


def tangent_axes(normal):
    x = np.array([1., 0., 0.])
    x -= normal * (x @ normal)
    if np.linalg.norm(x) < 1e-6:
        x = np.cross(normal, [0., 1., 0.])
    x /= np.linalg.norm(x)
    return np.column_stack((x, np.cross(normal, x)))


def measure(rgb, points, K, distortion=(), seed=100):
    if not np.isfinite(K).all() or K[0, 0] <= 0 or K[1, 1] <= 0:
        raise ValueError('invalid camera intrinsics')
    mask = orange_mask(rgb)
    yy, xx = np.where(mask)
    if len(xx) < 200:
        raise ValueError('orange component missing')
    h, w = mask.shape
    if xx.min() <= 1 or yy.min() <= 1 or xx.max() >= w-2 or yy.max() >= h-2:
        raise ValueError('object silhouette truncated at image boundary')
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    points = points[np.isfinite(points).all(1) & (points[:, 2] > 0.01)]
    u, v, valid = project(points, K, distortion, w, h)
    inside = np.zeros(len(points), bool)
    ids = np.flatnonzero(valid)
    inside[ids] = mask[v[ids], u[ids]]
    # Fit background support, excluding target silhouette.
    normal, d, rms, fraction = fit_plane(points[~inside], seed=seed)
    heights = -(points @ normal + d)
    object_selection = inside & (heights > 0.004)
    q = points[object_selection]
    if len(q) < 100:
        raise ValueError('insufficient measured above-table target surface')
    object_heights = heights[object_selection]
    observed_top = float(np.percentile(object_heights, 98))
    top_band = float(np.percentile(object_heights, 99.5) - np.percentile(object_heights, 95))
    if top_band > 0.008:
        raise ValueError('top surface depth tail unstable/outliers')
    basis = tangent_axes(normal)
    # Metric spans, unlike singular values, do not grow with sqrt(point count).
    xy = q @ basis
    visible_spans = np.percentile(xy, 98, axis=0) - np.percentile(xy, 2, axis=0)
    center_px = np.array([[float(xx.mean()), float(yy.mean())]])
    # Apparent center at measured mid-height. Not sphere fit or verified TCP.
    apparent_center = intersect(rays(center_px, K, distortion), normal, d, observed_top / 2)[0]
    silhouette_points = intersect(rays(np.column_stack((xx, yy)), K, distortion),
                                  normal, d, observed_top / 2)
    silhouette_xy = silhouette_points @ basis
    apparent_spans = np.percentile(silhouette_xy, 99, axis=0) - np.percentile(silhouette_xy, 1, axis=0)
    occupied = np.unique(v[object_selection] * w + u[object_selection])
    coverage = float(len(occupied) / len(xx))
    result = {
        'cloud_frame_semantics': 'registered cloud projected to raw RGB using RGB K,D; alignment assumption needs independent validation',
        'orange_pixels': int(len(xx)),
        'rgb_bbox_xyxy_px': [int(xx.min()), int(yy.min()), int(xx.max()), int(yy.max())],
        'orange_cloud_points': int(len(q)),
        'unique_above_table_depth_fraction': coverage,
        'table_normal_away_from_camera': normal.tolist(),
        'table_plane_d_m': d, 'table_rms_m': rms, 'table_inlier_fraction': fraction,
        'observed_top_height_m': observed_top,
        'top_95_to_99_5_span_m': top_band,
        'observed_surface_center_m': np.median(q, axis=0).tolist(),
        'observed_tangent_spans_m_lower_bounds': visible_spans.tolist(),
        'apparent_center_at_measured_half_height_m': apparent_center.tolist(),
        'apparent_silhouette_spans_at_half_height_m': apparent_spans.tolist(),
        'measurement_model': 'independent measured height and apparent tangent spans; no sphere or size prior',
    }
    return result, {'rgb': rgb, 'orange_mask': mask, 'points': points,
                    'object_points': q, 'K': K, 'D': np.asarray(distortion),
                    'table_normal': normal, 'table_d': np.array(d)}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--frames', type=int, default=10)
    ap.add_argument('--timeout', type=float, default=60)
    ap.add_argument('--output', type=Path, required=True)
    ap.add_argument('--require-home-arm-state', action='store_true')
    args = ap.parse_args()
    if not 5 <= args.frames <= 30 or not 0 < args.timeout <= 180:
        ap.error('frames 5..30 and timeout 0..180 required')
    if args.output.exists():
        ap.error('refuse to overwrite report')
    # Lazy ROS imports allow pure geometry regression tests without ROS/SSH.
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image, PointCloud2
    from sensor_msgs_py import point_cloud2
    from servo_controller_msgs.msg import ServoStateList

    rclpy.init()
    node = rclpy.create_node('orange_measurement_readonly')
    latest, arrivals, states, state_times = {}, {}, {}, {}
    samples, errors, reasons = [], [], []
    last_rgb, last_cloud = None, None
    saved = None

    def callback(key):
        def receive(message):
            latest[key] = message
            arrivals[key] = time.monotonic()
        return receive

    def servo(message):
        now = time.monotonic()
        for item in message.servo_state:
            sid, value = int(item.id), int(item.position)
            states[sid], state_times[sid] = value, now
            if sid in HOME and abs(value - HOME[sid]) > 8:
                reasons.append('arm/gripper left required home state')

    for typ, topic, key in ((Image, '/depth_cam/rgb/image_raw', 'rgb'),
                            (PointCloud2, '/depth_cam/depth_registered/points', 'cloud'),
                            (CameraInfo, '/depth_cam/rgb/camera_info', 'info')):
        node.create_subscription(typ, topic, callback(key), qos_profile_sensor_data)
    node.create_subscription(ServoStateList, '/controller_manager/servo_states', servo, 10)
    deadline = time.monotonic() + args.timeout
    try:
        while time.monotonic() < deadline and len(samples) < args.frames:
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()
            if reasons:
                break
            if not all(k in latest for k in ('rgb', 'cloud', 'info')):
                continue
            if any(now - arrivals[k] > 1.0 for k in ('rgb', 'cloud')):
                continue
            if not all(i in states and now-state_times[i] < 1.0 for i in HOME):
                continue
            rgb_msg, cloud, info = latest['rgb'], latest['cloud'], latest['info']
            rs = (rgb_msg.header.stamp.sec, rgb_msg.header.stamp.nanosec)
            cs = (cloud.header.stamp.sec, cloud.header.stamp.nanosec)
            if rs == last_rgb or cs == last_cloud:
                continue
            gap = abs((rs[0]-cs[0]) + (rs[1]-cs[1])*1e-9)
            if gap > 0.03 or abs(arrivals['rgb']-arrivals['cloud']) > 0.08:
                continue
            last_rgb, last_cloud = rs, cs
            try:
                if cloud.header.frame_id != 'depth_camera_link':
                    raise ValueError('unexpected cloud frame: ' + cloud.header.frame_id)
                if (rgb_msg.width, rgb_msg.height) != (info.width, info.height):
                    raise ValueError('RGB/CameraInfo resolution mismatch')
                if info.distortion_model not in ('plumb_bob', ''):
                    raise ValueError('unsupported distortion model')
                if rgb_msg.encoding not in ('rgb8', 'bgr8'):
                    raise ValueError('unsupported RGB encoding')
                rgb = np.ndarray((rgb_msg.height, rgb_msg.width, 3), np.uint8,
                                 buffer=rgb_msg.data, strides=(rgb_msg.step, 3, 1)).copy()
                if rgb_msg.encoding == 'bgr8':
                    rgb = rgb[:, :, ::-1].copy()
                points = point_cloud2.read_points_numpy(cloud, field_names=('x', 'y', 'z'), skip_nans=True)
                row, saved = measure(rgb, points, np.asarray(info.k).reshape(3, 3), list(info.d), 100+len(samples))
                row.update(rgb_stamp=rs, cloud_stamp=cs, cloud_frame=cloud.header.frame_id,
                           arm_pulses_id6_to_id1=[states[i] for i in (6, 5, 4, 3, 2, 1)])
                samples.append(row)
                print('FRAME ' + json.dumps(row, allow_nan=False), flush=True)
            except Exception as exc:
                errors.append({'rgb_stamp': rs, 'error': str(exc)})
                print('FRAME_ERROR ' + json.dumps(errors[-1]), flush=True)
                if len(errors) >= 5:
                    reasons.append('five frame processing failures; stopped')
                    break
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if len(samples) != args.frames:
        reasons.append('requested fresh frame count not reached')
    result = {
        'schema': 'orange-rgbd-measurement-v2', 'frames_requested': args.frames,
        'valid_frames': len(samples), 'samples': samples, 'errors': errors,
        'user_size_prior_used': False, 'user_height_prior_used': False,
        'sphere_shape_assumed': False, 'servo_command_sent': False,
        'execution_allowed': False, 'motion_command_available': False,
        'arm_feedback_id6_to_id1': [states.get(i) for i in (6, 5, 4, 3, 2, 1)],
        'limitations': ['single-view hidden surfaces unknown',
                        'top height is observed robust quantile, not guaranteed full height',
                        'apparent center/spans are mid-height projection diagnostics',
                        'RGB-D registration not independently calibrated for this target',
                        'wood-block XY/height/TCP correction not applied',
                        'gripper width and gentle contact control not validated'],
    }
    if samples:
        values = np.array([[s['observed_top_height_m'], *s['apparent_silhouette_spans_at_half_height_m'],
                            *s['apparent_center_at_measured_half_height_m']] for s in samples])
        median = np.median(values, axis=0)
        mad = np.median(np.abs(values-median), axis=0)
        if np.max(mad) > 0.003 or np.max(np.ptp(values, axis=0)) > 0.010:
            reasons.append('temporal geometry spread exceeds measurement gate')
        result['measurement'] = {'observed_top_height_m': float(median[0]),
                                 'apparent_tangent_spans_m': median[1:3].tolist(),
                                 'apparent_center_camera_m': median[3:].tolist(),
                                 'mad_height_spans_center_m': mad.tolist(),
                                 'unique_depth_fraction_min': min(s['unique_above_table_depth_fraction'] for s in samples)}
    result['quality'] = {'measurement_stable': not reasons, 'rejection_reasons': reasons,
                         'absolute_accuracy_verified': False, 'grasp_ready': False}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if saved is not None:
        np.savez_compressed(args.output.with_suffix('.npz'), **saved)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
    print('SUMMARY ' + json.dumps({k: v for k, v in result.items() if k not in ('samples', 'errors')}, indent=2), flush=True)
    return 0 if not reasons else 2


if __name__ == '__main__':
    raise SystemExit(main())
