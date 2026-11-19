#!/usr/bin/env python3
"""Read-only synchronized depth audit; no object-height prior or servo publisher.

Counts elevated points rather than assuming their height. Histogram peaks are
provisional diagnostics, not validated object heights or executable grasp poses.
Run beside sample_online_red_object_pose.py in the ROS environment.
"""
import argparse
import json
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from servo_controller_msgs.msg import ServoStateList
from kinematics_msgs.srv import GetRobotPose
from sample_online_red_object_pose import (
    cloud_xyz, fit_plane, project_registered, red_mask_and_axis,
)


def analyze(rgb, depth, cloud, info, index):
    mask, center, _, _, _, bbox = red_mask_and_axis(rgb)
    points = cloud_xyz(cloud)
    normal, d, heights, _, residuals = fit_plane(points, 0.003, 42 + index)
    u, v, inside = project_registered(points, info, rgb.width, rgb.height)
    hit = np.zeros(len(points), dtype=bool)
    ii = np.flatnonzero(inside)
    hit[ii] = mask[v[ii], u[ii]]
    dtype = '>u2' if depth.is_bigendian else '<u2'
    if depth.encoding not in ('mono16', '16UC1'):
        raise ValueError('unsupported depth encoding')
    raw = np.ndarray((depth.height, depth.width), dtype=dtype,
                     buffer=depth.data, strides=(depth.step, 2)).copy()
    valid = raw > 0
    raw_z = raw[valid].astype(float) / 1000
    same_order = len(raw_z) == len(points)
    above = hit & (heights > 0.005) & (heights < 0.150)
    hist, edges = np.histogram(heights[above] * 1000, bins=np.arange(5, 152, 2))
    peak = int(np.argmax(hist))
    row = {
        'stamp': [rgb.header.stamp.sec, rgb.header.stamp.nanosec],
        'red_pixels': int(mask.sum()), 'rgb_center_px': center.tolist(),
        'rgb_bbox_xyxy_px': bbox, 'cloud_points': len(points),
        'depth_valid_pixels': int(valid.sum()),
        'depth_min_mm': int(raw[valid].min()) if valid.any() else None,
        'depth_cloud_z_max_error_m': (
            float(np.max(np.abs(raw_z - points[:, 2]))) if same_order else None),
        'plane_normal': normal.tolist(), 'plane_d_m': d,
        'plane_rms_mm': float(np.sqrt(np.mean(residuals ** 2)) * 1000),
        'red_cloud_points': int(hit.sum()),
        'red_depth_fraction': float(hit.sum() / max(mask.sum(), 1)),
        'red_above_5mm_points': int(above.sum()),
        'all_above_5mm_points': int((heights > 0.005).sum()),
        'red_height_percentiles_mm': (
            np.percentile(heights[hit] * 1000, [0, 10, 50, 90, 100]).tolist()
            if hit.any() else []),
        'elevated_histogram_peak_mm_diagnostic_only': (
            float((edges[peak] + edges[peak + 1]) / 2) if hist[peak] else None),
        'elevated_histogram_peak_points': int(hist[peak]),
    }
    image = np.ndarray((rgb.height, rgb.width, 3), np.uint8,
                       buffer=rgb.data, strides=(rgb.step, 3, 1)).copy()
    if rgb.encoding == 'bgr8':
        image = image[:, :, ::-1]
    return row, dict(xyz=points, depth_mm=raw, rgb=image,
                     plane_normal=normal, plane_d_m=np.array(d))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--output-dir', required=True, type=Path)
    ap.add_argument('--frames', type=int, default=6)
    ap.add_argument('--timeout', type=float, default=45)
    args = ap.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    node = rclpy.create_node('depth_height_unconstrained_audit')
    caches = {k: {} for k in ('rgb', 'depth', 'cloud')}
    latest = {}
    servos = {}
    rows, errors = [], []

    def callback(key):
        def receive(msg):
            stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
            caches[key][stamp] = msg
            while len(caches[key]) > 12:
                del caches[key][next(iter(caches[key]))]
        return receive

    for key, typ, topic in (
        ('rgb', Image, '/depth_cam/rgb/image_raw'),
        ('depth', Image, '/depth_cam/depth/image_raw'),
        ('cloud', PointCloud2, '/depth_cam/depth_registered/points'),
    ):
        node.create_subscription(typ, topic, callback(key), qos_profile_sensor_data)
    for key, topic in (('rgb_info', '/depth_cam/rgb/camera_info'),
                       ('depth_info', '/depth_cam/depth/camera_info')):
        node.create_subscription(CameraInfo, topic,
                                 lambda msg, key=key: latest.update({key: msg}),
                                 qos_profile_sensor_data)
    node.create_subscription(ServoStateList, '/controller_manager/servo_states',
                             lambda msg: servos.update({int(s.id): int(s.position)
                                                        for s in msg.servo_state}), 10)
    fk_client = node.create_client(GetRobotPose, '/kinematics/get_current_pose')
    endpoint_pose = None
    expected = {6: 500, 5: 600, 4: 825, 3: 110, 2: 500, 1: 300}
    deadline = time.monotonic() + args.timeout
    used = set()
    last_stamp = None
    try:
        while time.monotonic() < deadline and len(rows) < args.frames:
            rclpy.spin_once(node, timeout_sec=0.05)
            if not all(k in latest for k in ('rgb_info', 'depth_info')):
                continue
            if not all(k in servos for k in expected):
                continue
            if any(abs(servos[k] - value) > 8 for k, value in expected.items()):
                errors.append('arm not at required home/open state')
                break
            common = set.intersection(*(set(c) for c in caches.values())) - used
            if last_stamp is not None:
                common = {stamp for stamp in common if stamp > last_stamp}
            if not common:
                continue
            stamp = max(common)
            last_stamp = stamp
            used.add(stamp)
            try:
                row, arrays = analyze(*(caches[k][stamp] for k in ('rgb', 'depth', 'cloud')),
                                      latest['rgb_info'], len(rows))
                rows.append(row)
                if len(rows) == 1:
                    np.savez_compressed(args.output_dir / 'synchronized_frame.npz', **arrays)
                print(json.dumps(row), flush=True)
            except Exception as exc:
                errors.append(f'{type(exc).__name__}: {exc}')
        if all(servos.get(k) == value for k, value in expected.items()):
            if fk_client.wait_for_service(timeout_sec=5.0):
                future = fk_client.call_async(GetRobotPose.Request())
                rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
                if future.done() and future.result() is not None:
                    pose = future.result().pose
                    endpoint_pose = [float(pose.position.x), float(pose.position.y),
                                     float(pose.position.z), float(pose.orientation.w),
                                     float(pose.orientation.x), float(pose.orientation.y),
                                     float(pose.orientation.z)]
    finally:
        node.destroy_node()
        rclpy.shutdown()
    infos = {key: {'K': list(msg.k), 'D': list(msg.d),
                   'frame': msg.header.frame_id}
             for key, msg in latest.items()}
    result = {'schema': 'unconstrained-depth-height-diagnostic-v1',
              'samples': rows, 'errors': errors, 'camera_info': infos,
              'frames_requested': args.frames, 'frames_collected': len(rows),
              'servo_feedback_latest': servos,
              'stable_at_required_home': all(servos.get(k) == value
                                             for k, value in expected.items()),
              'endpoint_pose_xyz_quaternion_wxyz': endpoint_pose,
              'endpoint_source': 'kinematics/get_current_pose after synchronized sampling',
              'object_height_prior_used': False, 'executable_grasp': False,
              'servo_command_sent': False}
    (args.output_dir / 'report.json').write_text(json.dumps(result, indent=2) + '\n')
    return 0 if len(rows) == args.frames and not errors else 2


if __name__ == '__main__':
    raise SystemExit(main())
