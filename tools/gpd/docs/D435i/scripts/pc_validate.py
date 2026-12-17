#!/usr/bin/env python3
"""D435i 点云质量验证脚本"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
import numpy as np


class PointCloudValidator(Node):
    def __init__(self):
        super().__init__('pc_validator')

        # 使用sensor_data QoS (best-effort)
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.sub = self.create_subscription(
            PointCloud2, '/camera/camera/depth/color/points',
            self.callback, qos)
        self.done = False
        self.get_logger().info('等待点云数据...')

    def callback(self, msg):
        if self.done:
            return
        self.done = True

        points = list(pc2.read_points(
            msg, field_names=('x', 'y', 'z'), skip_nans=True))
        arr = np.array(points, dtype=[('x', 'f4'), ('y', 'f4'), ('z', 'f4')])

        total = msg.width * msg.height
        valid = len(arr)

        print(f'\n=== 点云质量报告 ===')
        print(f'总点数(含NaN): {total}')
        print(f'有效点数: {valid}')
        print(f'有效率: {100*valid/total:.1f}%')

        if valid > 0:
            z = arr['z']
            print(f'\n深度Z范围: {z.min():.3f} ~ {z.max():.3f} m')
            print(f'深度Z均值: {z.mean():.3f} m')
            print(f'深度Z中位: {np.median(z):.3f} m')
            print(f'X范围: {arr["x"].min():.3f} ~ {arr["x"].max():.3f} m')
            print(f'Y范围: {arr["y"].min():.3f} ~ {arr["y"].max():.3f} m')

            # 近距离点统计(工作距离17-40cm)
            near = z[(z > 0.1) & (z < 0.4)]
            print(f'\n工作距离(0.1-0.4m)点数: {len(near)}')
        print(f'\nframe_id: {msg.header.frame_id}')


def main():
    rclpy.init()
    node = PointCloudValidator()
    # 超时保护: 最多spin 10秒
    import time
    start = time.time()
    while rclpy.ok() and not node.done and (time.time() - start) < 10:
        rclpy.spin_once(node, timeout_sec=0.5)
    if not node.done:
        node.get_logger().error('超时: 10秒内未收到点云!')
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
