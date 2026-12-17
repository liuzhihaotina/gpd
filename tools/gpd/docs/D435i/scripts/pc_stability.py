#!/usr/bin/env python3
"""点云稳定性测试 - 连续采集N帧"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
import numpy as np
import time


class StabilityTest(Node):
    def __init__(self, num_frames=20):
        super().__init__('stability_test')
        self.num_frames = num_frames
        self.count = 0
        self.stats = []

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.sub = self.create_subscription(
            PointCloud2, '/camera/camera/depth/color/points',
            self.callback, qos)
        self.get_logger().info(f'采集 {num_frames} 帧点云...')

    def callback(self, msg):
        self.count += 1
        points = list(pc2.read_points(msg, field_names=('z',), skip_nans=True))
        z_vals = [p[0] for p in points]

        valid = len(z_vals)
        z_mean = np.mean(z_vals) if valid > 0 else 0
        z_std = np.std(z_vals) if valid > 0 else 0

        self.stats.append({
            'frame': self.count,
            'valid_points': valid,
            'z_mean': z_mean,
            'z_std': z_std
        })

        print(f'帧{self.count:2d}: 有效点={valid:6d}, Z均值={z_mean:.3f}m, Z标准差={z_std:.3f}m')

        if self.count >= self.num_frames:
            self.summarize()

    def summarize(self):
        points = [s['valid_points'] for s in self.stats]
        z_means = [s['z_mean'] for s in self.stats]

        print(f'\n=== 稳定性统计 ({self.num_frames}帧) ===')
        print(f'点数: 均值={np.mean(points):.0f}, 标准差={np.std(points):.1f}, 变异系数={100*np.std(points)/np.mean(points):.2f}%')
        print(f'深度Z: 均值={np.mean(z_means):.3f}m, 标准差={np.std(z_means):.3f}m')
        print(f'点数范围: {min(points)} ~ {max(points)}')


def main():
    rclpy.init()
    node = StabilityTest(num_frames=20)

    start = time.time()
    while rclpy.ok() and node.count < node.num_frames and (time.time() - start) < 30:
        rclpy.spin_once(node, timeout_sec=0.5)

    if node.count < node.num_frames:
        node.get_logger().error(f'超时: 仅收到 {node.count}/{node.num_frames} 帧')

    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
