#!/usr/bin/env python3
"""Capture one aligned RGB/depth frame from the local D435i; no motion."""
import json
import os
import time
from pathlib import Path

import numpy as np
from PIL import Image


def capture(output_dir, *, timeout_s=10.0, color_topic='/camera/camera/color/image_raw',
            depth_topic='/camera/camera/aligned_depth_to_color/image_raw',
            info_topic='/camera/camera/color/camera_info'):
    if os.environ.get('ROS_DOMAIN_ID') != '100':
        raise RuntimeError('ROS_DOMAIN_ID_100_required')
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image as RosImage, CameraInfo

    def stamp(message):
        return (message.header.stamp.sec, message.header.stamp.nanosec)

    class Snap(Node):
        def __init__(self):
            super().__init__('d435i_snapshot')
            self.rgb = {}
            self.depth = {}
            self.info = None
            self.create_subscription(RosImage, color_topic,
                                     lambda m: self.rgb.setdefault(stamp(m), m),
                                     qos_profile_sensor_data)
            self.create_subscription(RosImage, depth_topic,
                                     lambda m: self.depth.setdefault(stamp(m), m),
                                     qos_profile_sensor_data)
            self.create_subscription(CameraInfo, info_topic, self.on_info,
                                     qos_profile_sensor_data)

        def on_info(self, message):
            self.info = message

    def decode_rgb(message):
        if message.encoding not in ('rgb8', 'bgr8'):
            raise ValueError('unsupported_rgb_encoding_' + message.encoding)
        image = np.ndarray((message.height, message.width, 3), np.uint8,
                           buffer=message.data, strides=(message.step, 3, 1)).copy()
        return image[:, :, ::-1] if message.encoding == 'bgr8' else image

    def decode_depth(message):
        if message.encoding == '32FC1':
            dtype = '>f4' if message.is_bigendian else '<f4'
            return np.ndarray((message.height, message.width), dtype,
                              buffer=message.data, strides=(message.step, 4)).copy()
        dtype = '>u2' if message.is_bigendian else '<u2'
        return (np.ndarray((message.height, message.width), dtype,
                           buffer=message.data, strides=(message.step, 2)).copy()
                .astype(np.float32) / 1000.0)

    rclpy.init()
    node = Snap()
    try:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline and not (node.rgb and node.depth and node.info):
            rclpy.spin_once(node, timeout_sec=0.2)
        if not (node.rgb and node.depth and node.info):
            raise TimeoutError('d435i_rgb_depth_or_info_missing')
        rgb_stamps = sorted(node.rgb)
        depth_stamps = sorted(node.depth)

        def seconds(value):
            return value[0] + value[1] * 1e-9

        delta, rgb_stamp, depth_stamp = min(
            (abs(seconds(a) - seconds(b)), a, b)
            for a in rgb_stamps for b in depth_stamps)
        rgb = decode_rgb(node.rgb[rgb_stamp])
        depth = decode_depth(node.depth[depth_stamp])
        output_dir = Path(output_dir)
        output_dir.mkdir(parents=True, exist_ok=True)
        Image.fromarray(rgb).save(output_dir / 'rgb.png')
        np.save(output_dir / 'depth_m.npy', depth)
        info = node.info
        payload = {
            'schema': 'd435i_snapshot_v1',
            'rgb_wh': [int(rgb.shape[1]), int(rgb.shape[0])],
            'depth_wh': [int(depth.shape[1]), int(depth.shape[0])],
            'stamp_delta_ms': round(delta * 1000.0, 3),
            'camera_info': {'fx': info.k[0], 'fy': info.k[4], 'cx': info.k[2],
                            'cy': info.k[5], 'width': info.width, 'height': info.height},
            'color_topic': color_topic, 'depth_topic': depth_topic,
            'captured_at': time.strftime('%Y-%m-%dT%H:%M:%S%z'),
            'motion_sent': False}
        (output_dir / 'metadata.json').write_text(
            json.dumps(payload, indent=2) + '\n')
        return payload
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', required=True)
    args = parser.parse_args()
    print(json.dumps(capture(args.output_dir), indent=2))
