#!/usr/bin/env python3
"""ROS-side read-only home-to-observation FK path and fresh image capture.

No servo publisher or automatic motion. FK service changes model state only.
Endpoint path/visibility checks do not verify whole-robot collision clearance.
"""
import argparse
import hashlib
import json
import time
from pathlib import Path

import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--expected-pulses', nargs=6, type=int,
                        default=[500, 600, 825, 110, 500, 300])
    parser.add_argument('--scan-id', type=int, choices=(5, 6), default=5)
    parser.add_argument('--scan-values', nargs='+', type=int, default=[600,605,610,615,620])
    args = parser.parse_args()
    if any(not 0 <= v <= 1000 for v in args.expected_pulses+args.scan_values) or args.expected_pulses[-1] != 300:
        parser.error('invalid pulse range or gripper not open')
    if args.output_dir.exists():
        parser.error('refuse overwrite')
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, CameraInfo
    from servo_controller_msgs.msg import ServoStateList
    from kinematics_msgs.srv import SetJointValue
    from PIL import Image as PILImage

    expected = dict(zip((6,5,4,3,2,1), args.expected_pulses))
    states, times, latest = {}, {}, {}
    rclpy.init()
    node = rclpy.create_node('aurora_marker_second_pose_preflight_readonly')

    def servo(message):
        for item in message.servo_state:
            states[int(item.id)] = int(item.position)
            times[int(item.id)] = time.monotonic()

    def callback(key):
        def receive(message):
            latest[key] = message
        return receive

    node.create_subscription(ServoStateList, '/controller_manager/servo_states', servo, 10)
    node.create_subscription(Image, '/depth_cam/rgb/image_raw', callback('image'), qos_profile_sensor_data)
    node.create_subscription(CameraInfo, '/depth_cam/rgb/camera_info', callback('info'), qos_profile_sensor_data)
    fk = node.create_client(SetJointValue, '/kinematics/set_joint_value_target')

    def check_state():
        if any(i not in states or time.monotonic()-times[i] > 1 or
               abs(states[i]-v) > 8 for i, v in expected.items()):
            raise RuntimeError('stale/mismatched home/open feedback: '+repr(states))

    try:
        end = time.monotonic()+12
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.1)
            if len(states) >= 6 and 'image' in latest and 'info' in latest:
                break
        check_state()
        before = states.copy()
        if not fk.wait_for_service(timeout_sec=5):
            raise RuntimeError('FK unavailable')
        rows = []
        # Sample nominal joint-interpolated path. This is NOT a swept-volume test.
        # Final home calculation restores FK model cache, without moving hardware.
        base = args.expected_pulses[:5]
        inputs = []
        for value in args.scan_values:
            candidate = base.copy()
            candidate[(6,5,4,3,2).index(args.scan_id)] = value
            inputs.append(candidate)
        for values in inputs+[base]:
            check_state()
            request = SetJointValue.Request()
            request.joint_value = [float(v) for v in values]
            future = fk.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=8)
            if not future.done() or future.result() is None or not future.result().solution:
                raise RuntimeError('FK failed')
            p = future.result().pose
            rows.append({'input_pulses_id6_to_id2': values,
                         'pose_xyz_wxyz': [p.position.x, p.position.y, p.position.z,
                                           p.orientation.w, p.orientation.x,
                                           p.orientation.y, p.orientation.z]})
        check_state()
        image, info = latest['image'], latest['info']
        stamp = image.header.stamp.sec+image.header.stamp.nanosec*1e-9
        if not 0 <= time.time()-stamp <= 2:
            raise RuntimeError('image stale')
        if image.encoding not in ('rgb8', 'bgr8'):
            raise RuntimeError('unsupported encoding')
        if (image.width, image.height) != (info.width, info.height):
            raise RuntimeError('RGB info resolution mismatch')
        pixels = np.ndarray((image.height, image.width, 3), dtype=np.uint8,
                            buffer=image.data, strides=(image.step, 3, 1)).copy()
        if image.encoding == 'bgr8':
            pixels = pixels[:, :, ::-1].copy()
        args.output_dir.mkdir(parents=True)
        PILImage.fromarray(pixels).save(args.output_dir/'current_rgb.png')
        path = Path('/home/ubuntu/ros2_ws/src/peripherals/config/camera_info.yaml')
        report = {'schema': 'aurora-second-marker-pose-preflight-v1',
                  'feedback_before': before, 'feedback_after': states,
                  'nominal_path_fk': rows[:-1], 'restored_fk_cache': rows[-1],
                  'scan_joint_id': args.scan_id,
                  'rgb_stamp': [image.header.stamp.sec, image.header.stamp.nanosec],
                  'camera_info': {'K': list(info.k), 'D': list(info.d),
                                  'width': info.width, 'height': info.height,
                                  'frame_id': info.header.frame_id,
                                  'distortion_model': info.distortion_model},
                  'camera_config_sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
                  'whole_robot_collision_verified': False,
                  'execution_allowed': False, 'servo_command_sent': False}
        (args.output_dir/'preflight.json').write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report, indent=2), flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
