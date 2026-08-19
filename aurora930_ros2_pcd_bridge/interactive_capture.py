#!/usr/bin/env python3
"""交互式RGB+点云捕捉工具（D435i）

显示实时RGB画面，支持：
  - 鼠标点击标记目标位置
  - 空格键保存当前帧（RGB图像 + 点云 + 目标位置）
  - 自动命名并保存到指定目录

使用场景：
  - 人工确认抓取目标位置
  - 数据集采集（RGB-D配对）
  - 调试相机对齐

用法：
  # 基本使用（默认D435i话题）
  python3 interactive_capture.py
  
  # 自定义话题
  python3 interactive_capture.py --color-topic /camera/color/image_raw --pc-topic /camera/depth/color/points
  
  # 指定输出目录
  python3 interactive_capture.py --output ./captured_data

交互：
  - 鼠标左键：标记目标位置（显示十字）
  - 空格键：保存当前帧（RGB + 点云 + 标记位置）
  - r键：清除标记
  - q键：退出

输出文件：
  capture_YYYYMMDD_HHMMSS.png      # RGB图像（带标记）
  capture_YYYYMMDD_HHMMSS.pcd      # 点云
  capture_YYYYMMDD_HHMMSS.json     # 元数据（目标像素坐标、时间戳等）
"""
import sys
import argparse
from pathlib import Path
from datetime import datetime
import json
import numpy as np
import cv2

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from sensor_msgs.msg import Image, PointCloud2
    from cv_bridge import CvBridge
    import sensor_msgs_py.point_cloud2 as pc2
except ImportError:
    print("错误: 需要ROS2环境", file=sys.stderr)
    print("请先 source /opt/ros/humble/setup.bash", file=sys.stderr)
    sys.exit(1)


class InteractiveCapture(Node):
    def __init__(self, color_topic, pc_topic, output_dir):
        super().__init__('interactive_capture')
        
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        
        self.bridge = CvBridge()
        self.latest_image = None
        self.latest_pc = None
        self.target_point = None  # (x, y) 像素坐标
        self.display_image = None
        
        # 使用 sensor_data QoS (best-effort) 匹配相机发布者
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # 订阅RGB和点云
        self.color_sub = self.create_subscription(
            Image, color_topic, self.color_callback, qos)
        self.pc_sub = self.create_subscription(
            PointCloud2, pc_topic, self.pc_callback, qos)
        
        self.get_logger().info("=== 交互式捕捉工具 ===")
        self.get_logger().info(f"RGB话题: {color_topic}")
        self.get_logger().info(f"点云话题: {pc_topic}")
        self.get_logger().info(f"输出目录: {self.output_dir}")
        self.get_logger().info("\n操作说明:")
        self.get_logger().info("  左键点击 - 标记目标位置")
        self.get_logger().info("  空格键   - 保存当前帧")
        self.get_logger().info("  r键      - 清除标记")
        self.get_logger().info("  q键      - 退出")
    
    def color_callback(self, msg):
        """接收RGB图像"""
        self.latest_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        self.update_display()
    
    def pc_callback(self, msg):
        """接收点云"""
        self.latest_pc = msg
    
    def update_display(self):
        """更新显示画面（叠加标记）"""
        if self.latest_image is None:
            return
        
        self.display_image = self.latest_image.copy()
        
        # 绘制目标标记
        if self.target_point is not None:
            x, y = self.target_point
            # 绘制十字
            color = (0, 255, 0)  # 绿色
            thickness = 2
            size = 20
            cv2.line(self.display_image, (x-size, y), (x+size, y), color, thickness)
            cv2.line(self.display_image, (x, y-size), (x, y+size), color, thickness)
            cv2.circle(self.display_image, (x, y), 5, color, -1)
            
            # 显示坐标
            text = f"Target: ({x}, {y})"
            cv2.putText(self.display_image, text, (x+25, y-10),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
        
        # 显示提示信息
        h, w = self.display_image.shape[:2]
        info_bg = self.display_image.copy()
        cv2.rectangle(info_bg, (5, 5), (w-5, 80), (0, 0, 0), -1)
        cv2.addWeighted(info_bg, 0.5, self.display_image, 0.5, 0, self.display_image)
        
        cv2.putText(self.display_image, "Click: Mark target | Space: Save | R: Reset | Q: Quit",
                   (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        
        pc_status = "OK" if self.latest_pc is not None else "Waiting..."
        status_color = (0, 255, 0) if self.latest_pc is not None else (0, 165, 255)
        cv2.putText(self.display_image, f"RGB: OK | PointCloud: {pc_status}",
                   (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.5, status_color, 1)
        
        if self.target_point is not None:
            cv2.putText(self.display_image, f"Target marked at ({self.target_point[0]}, {self.target_point[1]})",
                       (10, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
    
    def mouse_callback(self, event, x, y, flags, param):
        """鼠标回调：标记目标位置"""
        if event == cv2.EVENT_LBUTTONDOWN:
            self.target_point = (x, y)
            self.get_logger().info(f"目标位置标记在: ({x}, {y})")
            self.update_display()
    
    def get_3d_point(self, px, py):
        """从点云中获取像素(px, py)对应的3D坐标"""
        if self.latest_pc is None:
            return None
        
        try:
            # 读取点云数据
            # D435i点云通常是organized（width x height结构）
            width = self.latest_pc.width
            height = self.latest_pc.height
            
            if width == 0 or height == 0:
                self.get_logger().warn("点云不是organized格式")
                return None
            
            # 检查坐标是否在范围内
            if px < 0 or px >= width or py < 0 or py >= height:
                self.get_logger().warn(f"像素坐标超出范围: ({px}, {py})")
                return None
            
            # 从organized点云中提取单点
            # 点云索引 = row * width + col
            idx = py * width + px
            
            # 读取该点的xyz
            points_list = list(pc2.read_points(
                self.latest_pc,
                field_names=['x', 'y', 'z'],
                skip_nans=False,
                uvs=[(px, py)]
            ))
            
            if len(points_list) > 0:
                x, y, z = points_list[0]
                # 检查是否为有效点（不是NaN）
                if np.isnan(x) or np.isnan(y) or np.isnan(z):
                    return None
                return (float(x), float(y), float(z))
            
            return None
            
        except Exception as e:
            self.get_logger().error(f"获取3D坐标失败: {e}")
            return None
    
    def save_capture(self):
        """保存当前帧（RGB + 点云 + 元数据）"""
        if self.latest_image is None:
            self.get_logger().warn("没有RGB图像，跳过保存")
            return False
        
        if self.latest_pc is None:
            self.get_logger().warn("没有点云数据，跳过保存")
            return False
        
        # 生成时间戳文件名
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        base_name = f"capture_{timestamp}"
        
        # 保存RGB图像（带标记）
        img_path = self.output_dir / f"{base_name}.png"
        cv2.imwrite(str(img_path), self.display_image)
        self.get_logger().info(f"✓ 保存RGB: {img_path}")
        
        # 保存原始图像（无标记）
        img_raw_path = self.output_dir / f"{base_name}_raw.png"
        cv2.imwrite(str(img_raw_path), self.latest_image)
        
        # 保存点云（转换为PCD格式）
        pcd_path = self.output_dir / f"{base_name}.pcd"
        if self.save_pointcloud(pcd_path):
            self.get_logger().info(f"✓ 保存点云: {pcd_path}")
        else:
            self.get_logger().error(f"✗ 点云保存失败")
            return False
        
        # 保存元数据
        metadata = {
            'timestamp': timestamp,
            'datetime': datetime.now().isoformat(),
            'rgb_file': f"{base_name}.png",
            'rgb_raw_file': f"{base_name}_raw.png",
            'pcd_file': f"{base_name}.pcd",
            'image_size': {
                'width': self.latest_image.shape[1],
                'height': self.latest_image.shape[0]
            },
            'pointcloud_size': {
                'width': self.latest_pc.width,
                'height': self.latest_pc.height,
                'is_organized': self.latest_pc.width > 0 and self.latest_pc.height > 0
            }
        }
        
        # 添加目标位置信息
        if self.target_point is not None:
            px, py = self.target_point
            metadata['target_pixel'] = {'x': px, 'y': py}
            
            # 尝试获取3D坐标
            point_3d = self.get_3d_point(px, py)
            if point_3d is not None:
                metadata['target_3d'] = {
                    'x': point_3d[0],
                    'y': point_3d[1],
                    'z': point_3d[2]
                }
                self.get_logger().info(
                    f"  目标3D坐标: x={point_3d[0]:.4f} y={point_3d[1]:.4f} z={point_3d[2]:.4f}m")
            else:
                metadata['target_3d'] = None
                self.get_logger().warn("  目标点深度无效（可能是NaN）")
        else:
            metadata['target_pixel'] = None
            metadata['target_3d'] = None
        
        json_path = self.output_dir / f"{base_name}.json"
        with open(json_path, 'w') as f:
            json.dump(metadata, f, indent=2)
        self.get_logger().info(f"✓ 保存元数据: {json_path}")
        
        self.get_logger().info(f"\n=== 捕捉完成 #{timestamp} ===\n")
        return True
    
    def save_pointcloud(self, pcd_path):
        """保存点云为PCD格式"""
        try:
            # 读取所有点
            points_list = list(pc2.read_points(
                self.latest_pc,
                field_names=['x', 'y', 'z', 'rgb'],
                skip_nans=True
            ))
            
            if len(points_list) == 0:
                self.get_logger().error("点云为空")
                return False
            
            # 写入PCD文件
            with open(pcd_path, 'w') as f:
                # PCD头部
                f.write("# .PCD v0.7 - Point Cloud Data file format\n")
                f.write("VERSION 0.7\n")
                f.write("FIELDS x y z rgb\n")
                f.write("SIZE 4 4 4 4\n")
                f.write("TYPE F F F U\n")
                f.write("COUNT 1 1 1 1\n")
                f.write(f"WIDTH {len(points_list)}\n")
                f.write("HEIGHT 1\n")
                f.write("VIEWPOINT 0 0 0 1 0 0 0\n")
                f.write(f"POINTS {len(points_list)}\n")
                f.write("DATA ascii\n")
                
                # 写入点数据
                for point in points_list:
                    if len(point) == 4:
                        x, y, z, rgb = point
                        # rgb可能是打包的uint32
                        rgb_int = int(rgb) if not np.isnan(rgb) else 0
                        f.write(f"{x:.6f} {y:.6f} {z:.6f} {rgb_int}\n")
                    else:
                        # 没有rgb信息，只有xyz
                        x, y, z = point[:3]
                        f.write(f"{x:.6f} {y:.6f} {z:.6f} 0\n")
            
            return True
            
        except Exception as e:
            self.get_logger().error(f"保存点云失败: {e}")
            return False
    
    def run(self):
        """主循环"""
        window_name = "Interactive Capture - D435i"
        cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(window_name, 1280, 720)
        cv2.setMouseCallback(window_name, self.mouse_callback)
        
        self.get_logger().info("等待图像流...")
        
        rate = self.create_rate(30)  # 30 Hz
        
        try:
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.01)
                
                if self.display_image is not None:
                    cv2.imshow(window_name, self.display_image)
                
                key = cv2.waitKey(1) & 0xFF
                
                if key == ord(' '):
                    # 空格：保存
                    self.save_capture()
                
                elif key == ord('r') or key == ord('R'):
                    # R：重置标记
                    self.target_point = None
                    self.get_logger().info("清除标记")
                    self.update_display()
                
                elif key == ord('q') or key == ord('Q'):
                    # Q：退出
                    break
                
                rate.sleep()
        
        except KeyboardInterrupt:
            pass
        
        finally:
            cv2.destroyAllWindows()
            self.get_logger().info("退出")


def main():
    parser = argparse.ArgumentParser(
        description="交互式RGB+点云捕捉工具（D435i）",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
示例:
  # 使用D435i默认话题
  python3 interactive_capture.py
  
  # 自定义话题
  python3 interactive_capture.py \\
    --color-topic /camera/camera/color/image_raw \\
    --pc-topic /camera/camera/depth/color/points
  
  # 指定输出目录
  python3 interactive_capture.py --output ./my_captures
        """
    )
    
    parser.add_argument('--color-topic', 
                       default='/camera/camera/color/image_raw',
                       help='RGB图像话题 (默认: D435i)')
    parser.add_argument('--pc-topic',
                       default='/camera/camera/depth/color/points', 
                       help='点云话题 (默认: D435i)')
    parser.add_argument('--output', '-o',
                       default='./captured_data',
                       help='输出目录 (默认: ./captured_data)')
    
    args = parser.parse_args()
    
    rclpy.init()
    node = InteractiveCapture(args.color_topic, args.pc_topic, args.output)
    
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
