#!/usr/bin/env python3
"""Capture a stable Aurora RGB/cloud/CameraInfo/feedback bundle.

No motion publisher. FK service computes a pose for measured pulses only;
this does not move the arm and is not an independent position measurement.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import time
from pathlib import Path

import numpy as np

HOME = {6: 500, 5: 600, 4: 825, 3: 110, 2: 500, 1: 300}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--output-dir', type=Path, required=True)
    ap.add_argument('--frames', type=int, default=10)
    ap.add_argument('--settle-seconds', type=float, default=0.,
                    help='require fresh expected feedback continuously before capture')
    ap.add_argument('--pulse-tolerance', type=int, default=8)
    ap.add_argument('--expected-pulses', type=int, nargs=6,
                    default=[HOME[i] for i in (6, 5, 4, 3, 2, 1)],
                    metavar=('ID6', 'ID5', 'ID4', 'ID3', 'ID2', 'ID1'))
    args = ap.parse_args()
    expected = dict(zip((6, 5, 4, 3, 2, 1), args.expected_pulses))
    if any(not 0 <= v <= 1000 for v in expected.values()) or expected[1] != 300:
        ap.error('expected pulses must be 0..1000 with ID1 open at 300')
    if (args.output_dir.exists() or not 5 <= args.frames <= 20
            or not np.isfinite(args.settle_seconds) or not 0 <= args.settle_seconds <= 30
            or not 0 <= args.pulse_tolerance <= 8):
        ap.error('new output, 5..20 frames, settle 0..30s and tolerance 0..8 required')
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, CameraInfo, PointCloud2
    from sensor_msgs_py import point_cloud2
    from servo_controller_msgs.msg import ServoStateList
    from kinematics_msgs.srv import SetJointValue
    from PIL import Image as PILImage

    rclpy.init()
    node = rclpy.create_node('aurora_marker_bundle_readonly')
    latest, received, states, state_times = {}, {}, {}, {}
    records, reasons = [], []
    last_rgb, last_cloud = None, None
    args.output_dir.mkdir(parents=True)

    def callback(key):
        def receive(message):
            latest[key] = message
            received[key] = time.monotonic()
        return receive

    def servo(message):
        now = time.monotonic()
        for item in message.servo_state:
            sid, value = int(item.id), int(item.position)
            states[sid], state_times[sid] = value, now
            if sid in expected and abs(value-expected[sid]) > args.pulse_tolerance:
                reasons.append('arm left required stable/open pose')

    for typ, topic, key in ((Image, '/depth_cam/rgb/image_raw', 'rgb'),
                            (PointCloud2, '/depth_cam/depth_registered/points', 'cloud'),
                            (CameraInfo, '/depth_cam/rgb/camera_info', 'info')):
        node.create_subscription(typ, topic, callback(key), qos_profile_sensor_data)
    node.create_subscription(ServoStateList, '/controller_manager/servo_states', servo, 10)
    fk = node.create_client(SetJointValue, '/kinematics/set_joint_value_target')

    def header(message):
        return {'stamp': [message.header.stamp.sec, message.header.stamp.nanosec],
                'frame_id': message.header.frame_id}

    def stamp(message):
        return message.header.stamp.sec + message.header.stamp.nanosec*1e-9

    def feedback(label):
        now = time.monotonic()
        if any(i not in states or now-state_times[i] > 1 for i in expected):
            raise RuntimeError(label+': incomplete/stale feedback')
        if reasons or any(abs(states[i]-v) > args.pulse_tolerance for i, v in expected.items()):
            raise RuntimeError(label+': state mismatch')
        return {str(i): {'pulse': states[i], 'receipt_age_s': now-state_times[i]} for i in expected}

    deadline = time.monotonic()+60
    try:
        if not fk.wait_for_service(timeout_sec=5):
            raise RuntimeError('FK unavailable')
        settle_started = None
        settle_start_deadline = time.monotonic()+12
        while args.settle_seconds > 0:
            rclpy.spin_once(node, timeout_sec=.05)
            if reasons:
                raise RuntimeError(reasons[0])
            now=time.monotonic()
            fresh=all(i in states and now-state_times[i] <= 1 for i in expected)
            if not fresh:
                if settle_started is not None:
                    raise RuntimeError('feedback became stale during settle interval')
                if now > settle_start_deadline:
                    raise RuntimeError('feedback missing before settle interval')
                continue
            feedback('settle interval')
            if settle_started is None:
                settle_started=now
            if now-settle_started >= args.settle_seconds:
                break
        settle_observed_s = time.monotonic()-settle_started if settle_started is not None else 0.
        deadline = time.monotonic()+60
        while time.monotonic() < deadline and len(records) < args.frames:
            rclpy.spin_once(node, timeout_sec=.05)
            if reasons:
                raise RuntimeError(reasons[0])
            if not all(k in latest for k in ('rgb', 'cloud', 'info')):
                continue
            now = time.monotonic()
            if any(now-received[k] > 1 for k in latest):
                continue
            if not all(i in states and now-state_times[i] <= 1 for i in expected):
                continue
            rgb, cloud, info = latest['rgb'], latest['cloud'], latest['info']
            rs, cs = header(rgb)['stamp'], header(cloud)['stamp']
            if rs == last_rgb or cs == last_cloud:
                continue
            if abs(stamp(rgb)-stamp(cloud)) > .03 or abs(stamp(rgb)-stamp(info)) > .15:
                continue
            if any(not 0 <= time.time()-stamp(m) <= 2 for m in (rgb, cloud, info)):
                continue
            before = feedback('before capture')
            if rgb.encoding not in ('rgb8', 'bgr8') or cloud.header.frame_id != 'depth_camera_link':
                raise RuntimeError('unsupported image encoding/cloud frame')
            if (rgb.width, rgb.height) != (info.width, info.height):
                raise RuntimeError('CameraInfo image dimensions mismatch')
            if info.distortion_model != 'plumb_bob':
                raise RuntimeError('unexpected RGB distortion model')
            image = np.ndarray((rgb.height, rgb.width, 3), np.uint8, buffer=rgb.data,
                               strides=(rgb.step, 3, 1)).copy()
            if rgb.encoding == 'bgr8':
                image = image[:, :, ::-1].copy()
            points = np.asarray(point_cloud2.read_points_numpy(
                cloud, field_names=('x', 'y', 'z'), skip_nans=True), dtype=float).reshape(-1, 3)
            pulses = [before[str(i)]['pulse'] for i in (6, 5, 4, 3, 2)]
            request = SetJointValue.Request()
            request.joint_value = [float(p) for p in pulses]
            future = fk.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=8)
            if not future.done() or future.result() is None or not future.result().solution:
                raise RuntimeError('computed FK failed')
            after = feedback('after FK')
            if any(abs(after[str(i)]['pulse']-before[str(i)]['pulse']) > 2 for i in expected):
                raise RuntimeError('feedback not stable across capture/FK')
            p = future.result().pose
            index = len(records)
            image_name, cloud_name = f'rgb_{index:02d}.png', f'cloud_{index:02d}.npz'
            PILImage.fromarray(image).save(args.output_dir/image_name)
            np.savez_compressed(args.output_dir/cloud_name, points=points.astype(np.float32))
            ci = {**header(info), 'width': info.width, 'height': info.height,
                  'distortion_model': info.distortion_model, 'K': list(info.k),
                  'D': list(info.d), 'R': list(info.r), 'P': list(info.p),
                  'binning_x': info.binning_x, 'binning_y': info.binning_y,
                  'roi': {'x_offset': info.roi.x_offset, 'y_offset': info.roi.y_offset,
                          'height': info.roi.height, 'width': info.roi.width,
                          'do_rectify': info.roi.do_rectify}}
            records.append({'index': index, 'image': image_name, 'cloud': cloud_name,
                            'rgb_header': header(rgb), 'cloud_header': header(cloud),
                            'camera_info': ci, 'feedback_before': before, 'feedback_after': after,
                            'fk_input_id6_to_id2': pulses,
                            'computed_fk_xyz_wxyz': [p.position.x, p.position.y, p.position.z,
                                                    p.orientation.w, p.orientation.x,
                                                    p.orientation.y, p.orientation.z],
                            'rgb_cloud_gap_s': abs(stamp(rgb)-stamp(cloud)),
                            'rgb_info_gap_s': abs(stamp(rgb)-stamp(info)),
                            'image_sha256': hashlib.sha256((args.output_dir/image_name).read_bytes()).hexdigest()})
            last_rgb, last_cloud = rs, cs
            print('FRAME', index, 'points', len(points), 'pulses', pulses, flush=True)
        if len(records) != args.frames:
            reasons.append('requested frame count not reached')
    except Exception as exc:
        reasons.append(str(exc))
    finally:
        node.destroy_node()
        rclpy.shutdown()
    source = Path('/home/ubuntu/ros2_ws/src/peripherals/config/camera_info.yaml')
    report = {'schema': 'aurora-marker-stable-bundle-v2', 'frames': records,
              'expected_id6_to_id1': args.expected_pulses,
              'pulse_tolerance': args.pulse_tolerance,
              'settle_required_s': args.settle_seconds,
              'settle_feedback_observed_s': locals().get('settle_observed_s', 0.),
              'marker_required_for_capture': False,
              'servo_state_semantics': {
                  'source': '/controller_manager/servo_states',
                  'kind': 'controller_cached_target_pulses',
                  'hardware_position_measured': False,
                  'settle_means': 'cached targets and topic reception stayed stable; not physical settling',
                  'fk_input': 'controller target-cache pulses; model FK, not measured pose',
              },
              'quality': {'accepted': not reasons, 'rejection_reasons': reasons},
              'camera_config_sha256': hashlib.sha256(source.read_bytes()).hexdigest() if source.exists() else None,
              'marker_measurement': {'physical_x_forward_m': .0245, 'physical_y_left_m': .0249,
                                     'tool': 'user ruler', 'uncertainty_m': None,
                                     'decoded_corner_mapping_verified': False},
              'paper_flatness_verified': False, 'servo_command_sent': False,
              'execution_allowed': False,
              'limitations': ['servo_states are cached targets, not measured joint positions',
                              'stable cached targets do not prove physical arrival or settling',
                              'stable-state association, not hardware-triggered FK synchronization',
                              'computed FK is model output, not independent pose measurement',
                              'registered depth to RGB geometric chain remains unverified']}
    (args.output_dir/'report.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    print('CAPTURE', 'accepted' if not reasons else reasons, flush=True)
    return 0 if not reasons else 2


if __name__ == '__main__':
    raise SystemExit(main())
