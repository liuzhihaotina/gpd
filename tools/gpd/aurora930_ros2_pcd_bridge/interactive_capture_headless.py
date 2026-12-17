#!/usr/bin/env python3
"""交互式捕捉工具 - 无GUI版本（适用于Docker/SSH环境）

通过命令行交互方式标记目标并保存数据
适用于无显示器的远程环境
"""
import sys
import argparse
from pathlib import Path
from datetime import datetime
import json
import numpy as np
import yaml
from typing import Optional, List
from dataclasses import dataclass, asdict

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
    from sensor_msgs.msg import Image, CameraInfo, PointCloud2
    from cv_bridge import CvBridge
    import message_filters
    import sensor_msgs_py.point_cloud2 as pc2
    import cv2
except ImportError as e:
    print(f"错误: 缺少依赖 - {e}", file=sys.stderr)
    sys.exit(1)


@dataclass
class TargetPoint:
    """目标点数据结构"""
    id: int
    pixel_x: int
    pixel_y: int
    depth: float
    cam_x: float
    cam_y: float
    cam_z: float
    base_x: Optional[float] = None
    base_y: Optional[float] = None
    base_z: Optional[float] = None
    depth_stddev: Optional[float] = None
    depth_valid_ratio: Optional[float] = None
    
    def to_dict(self):
        return asdict(self)


class InteractiveCaptureHeadless(Node):
    def __init__(self, color_topic: str, depth_topic: str, camera_info_topic: str,
                 pc_topic: str, output_dir: str, camera_info_file: Optional[str] = None,
                 roi_size: int = 30):
        super().__init__('interactive_capture_headless')
        
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        
        self.bridge = CvBridge()
        self.roi_size = roi_size
        
        self.latest_color: Optional[np.ndarray] = None
        self.latest_depth: Optional[np.ndarray] = None
        self.latest_pc: Optional[PointCloud2] = None
        self.camera_matrix: Optional[np.ndarray] = None
        self.dist_coeffs: Optional[np.ndarray] = None
        self.hand_eye_matrix: Optional[np.ndarray] = None
        
        self.targets: List[TargetPoint] = []
        self.next_target_id = 1
        
        if camera_info_file:
            self.load_camera_calibration(camera_info_file)
        
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        latched_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        self.camera_info_sub = self.create_subscription(
            CameraInfo, camera_info_topic, self.camera_info_callback, latched_qos)
        
        self.pc_sub = self.create_subscription(
            PointCloud2, pc_topic, self.pc_callback, sensor_qos)
        
        self.color_sub = message_filters.Subscriber(self, Image, color_topic, qos_profile=sensor_qos)
        self.depth_sub = message_filters.Subscriber(self, Image, depth_topic, qos_profile=sensor_qos)
        
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.color_sub, self.depth_sub],
            queue_size=10,
            slop=0.03
        )
        self.sync.registerCallback(self.synced_callback)
        
        self.get_logger().info("=== 无GUI模式交互式捕捉工具 ===")
        self.get_logger().info(f"输出目录: {self.output_dir}")
        self.get_logger().info(f"ROI大小: {roi_size}px")
        if self.hand_eye_matrix is not None:
            self.get_logger().info("✓ 手眼标定已加载")
    
    def load_camera_calibration(self, yaml_path: str):
        try:
            with open(yaml_path, 'r') as f:
                data = yaml.safe_load(f)
            
            if 'hand_eye_matrix' in data:
                self.hand_eye_matrix = np.array(data['hand_eye_matrix']).reshape(4, 4)
            
            if 'camera_matrix' in data:
                self.camera_matrix = np.array(data['camera_matrix']).reshape(3, 3)
                
        except Exception as e:
            self.get_logger().warn(f"加载标定文件失败: {e}")
    
    def camera_info_callback(self, msg: CameraInfo):
        if self.camera_matrix is None:
            self.camera_matrix = np.array(msg.k).reshape(3, 3)
            self.dist_coeffs = np.array(msg.d)
            self.get_logger().info("相机内参已接收")
    
    def synced_callback(self, color_msg: Image, depth_msg: Image):
        try:
            self.latest_color = self.bridge.imgmsg_to_cv2(color_msg, 'bgr8')
            depth_raw = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')
            
            if depth_raw.dtype == np.uint16:
                self.latest_depth = depth_raw.astype(np.float32) / 1000.0
            else:
                self.latest_depth = depth_raw.astype(np.float32)
            
            self.latest_depth[self.latest_depth == 0] = np.nan
            
        except Exception as e:
            self.get_logger().error(f"图像转换失败: {e}")
    
    def pc_callback(self, msg: PointCloud2):
        self.latest_pc = msg
    
    def pixel_to_3d(self, px: int, py: int, depth: float) -> Optional[tuple]:
        if self.camera_matrix is None or depth <= 0 or np.isnan(depth):
            return None
        
        fx = self.camera_matrix[0, 0]
        fy = self.camera_matrix[1, 1]
        cx = self.camera_matrix[0, 2]
        cy = self.camera_matrix[1, 2]
        
        x = (px - cx) * depth / fx
        y = (py - cy) * depth / fy
        z = depth
        
        return (x, y, z)
    
    def cam_to_base(self, x: float, y: float, z: float) -> Optional[tuple]:
        if self.hand_eye_matrix is None:
            return None
        
        p_cam = np.array([x, y, z, 1.0])
        p_base = self.hand_eye_matrix @ p_cam
        return (p_base[0], p_base[1], p_base[2])
    
    def get_depth_roi_stats(self, px: int, py: int) -> tuple:
        if self.latest_depth is None:
            return (0.0, 0.0, 0.0)
        
        h, w = self.latest_depth.shape
        half = self.roi_size // 2
        
        y1 = max(0, py - half)
        y2 = min(h, py + half)
        x1 = max(0, px - half)
        x2 = min(w, px + half)
        
        roi = self.latest_depth[y1:y2, x1:x2]
        valid = roi[~np.isnan(roi)]
        
        if len(valid) == 0:
            return (0.0, 0.0, 0.0)
        
        mean_depth = float(np.mean(valid))
        std_depth = float(np.std(valid))
        valid_ratio = len(valid) / roi.size
        
        return (mean_depth, std_depth, valid_ratio)
    
    def add_target(self, px: int, py: int):
        if self.latest_depth is None or self.camera_matrix is None:
            print("错误: 等待数据...")
            return False
        
        h, w = self.latest_depth.shape
        if px < 0 or px >= w or py < 0 or py >= h:
            print(f"错误: 坐标超出范围 ({px}, {py})")
            return False
        
        depth = self.latest_depth[py, px]
        
        if np.isnan(depth) or depth <= 0:
            mean_depth, _, valid_ratio = self.get_depth_roi_stats(px, py)
            if valid_ratio > 0.5:
                depth = mean_depth
                print(f"使用邻域均值: {depth:.3f}m")
            else:
                print("错误: 深度无效")
                return False
        
        cam_coords = self.pixel_to_3d(px, py, depth)
        if cam_coords is None:
            return False
        
        cam_x, cam_y, cam_z = cam_coords
        base_coords = self.cam_to_base(cam_x, cam_y, cam_z)
        base_x = base_coords[0] if base_coords else None
        base_y = base_coords[1] if base_coords else None
        base_z = base_coords[2] if base_coords else None
        
        mean_depth, std_depth, valid_ratio = self.get_depth_roi_stats(px, py)
        
        target = TargetPoint(
            id=self.next_target_id,
            pixel_x=px,
            pixel_y=py,
            depth=float(depth),
            cam_x=float(cam_x),
            cam_y=float(cam_y),
            cam_z=float(cam_z),
            base_x=base_x,
            base_y=base_y,
            base_z=base_z,
            depth_stddev=std_depth,
            depth_valid_ratio=valid_ratio
        )
        
        self.targets.append(target)
        self.next_target_id += 1
        
        print(f"\n✓ 目标 #{target.id} 已添加:")
        print(f"  像素: ({px}, {py})")
        print(f"  深度: {depth:.3f}m (std={std_depth:.3f}m, valid={valid_ratio*100:.1f}%)")
        print(f"  相机系: x={cam_x:.4f}, y={cam_y:.4f}, z={cam_z:.4f}")
        if base_coords:
            print(f"  基座系: x={base_x:.4f}, y={base_y:.4f}, z={base_z:.4f}")
        
        return True
    
    def save_capture(self) -> bool:
        if self.latest_color is None or self.latest_depth is None:
            print("错误: 等待数据...")
            return False
        
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        base_name = f"capture_{timestamp}"
        
        # 保存RGB
        img_path = self.output_dir / f"{base_name}.png"
        cv2.imwrite(str(img_path), self.latest_color)
        print(f"✓ RGB: {img_path}")
        
        # 保存深度
        depth_path = self.output_dir / f"{base_name}_depth.png"
        depth_mm = (self.latest_depth * 1000).astype(np.uint16)
        depth_mm[np.isnan(self.latest_depth)] = 0
        cv2.imwrite(str(depth_path), depth_mm)
        print(f"✓ 深度: {depth_path}")
        
        # 保存点云
        pcd_saved = False
        if self.latest_pc is not None:
            pcd_path = self.output_dir / f"{base_name}.pcd"
            if self.save_pointcloud(pcd_path):
                print(f"✓ 点云: {pcd_path}")
                pcd_saved = True
        
        # 保存元数据
        metadata = {
            'timestamp': timestamp,
            'datetime': datetime.now().isoformat(),
            'files': {
                'rgb': f"{base_name}.png",
                'depth': f"{base_name}_depth.png",
                'pointcloud': f"{base_name}.pcd" if pcd_saved else None,
            },
            'image_size': {
                'width': self.latest_color.shape[1],
                'height': self.latest_color.shape[0]
            },
            'camera_matrix': self.camera_matrix.tolist() if self.camera_matrix is not None else None,
            'hand_eye_matrix': self.hand_eye_matrix.tolist() if self.hand_eye_matrix is not None else None,
            'roi_size': self.roi_size,
            'targets': [t.to_dict() for t in self.targets],
        }
        
        json_path = self.output_dir / f"{base_name}.json"
        with open(json_path, 'w') as f:
            json.dump(metadata, f, indent=2)
        print(f"✓ 元数据: {json_path}")
        
        print(f"\n=== 保存完成: {len(self.targets)} 个目标 ===\n")
        return True
    
    def save_pointcloud(self, pcd_path: Path) -> bool:
        if self.latest_pc is None:
            return False
        
        try:
            points_list = list(pc2.read_points(
                self.latest_pc,
                field_names=['x', 'y', 'z', 'rgb'],
                skip_nans=True
            ))
            
            if len(points_list) == 0:
                return False
            
            with open(pcd_path, 'w') as f:
                f.write("# .PCD v0.7\n")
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
                
                for point in points_list:
                    if len(point) >= 4:
                        x, y, z, rgb = point[:4]
                        rgb_int = int(rgb) if not np.isnan(rgb) else 0
                        f.write(f"{x:.6f} {y:.6f} {z:.6f} {rgb_int}\n")
            
            return True
            
        except Exception as e:
            self.get_logger().error(f"保存点云失败: {e}")
            return False


def main():
    parser = argparse.ArgumentParser(description="交互式捕捉工具 - 无GUI版本")
    
    parser.add_argument('--color-topic', default='/camera/camera/color/image_raw')
    parser.add_argument('--depth-topic', default='/camera/camera/aligned_depth_to_color/image_raw')
    parser.add_argument('--camera-info-topic', default='/camera/camera/color/camera_info')
    parser.add_argument('--pc-topic', default='/camera/camera/depth/color/points')
    parser.add_argument('--camera-info', help='手眼标定YAML文件')
    parser.add_argument('--output', '-o', default='./captured_data')
    parser.add_argument('--roi-size', type=int, default=30)
    parser.add_argument('--auto-coords', help='自动捕捉坐标文件（格式：x,y每行）')
    
    args = parser.parse_args()
    
    rclpy.init()
    node = InteractiveCaptureHeadless(
        color_topic=args.color_topic,
        depth_topic=args.depth_topic,
        camera_info_topic=args.camera_info_topic,
        pc_topic=args.pc_topic,
        output_dir=args.output,
        camera_info_file=args.camera_info,
        roi_size=args.roi_size
    )
    
    print("\n等待数据流...")
    # 等待数据
    import time
    for i in range(10):
        rclpy.spin_once(node, timeout_sec=0.5)
        if node.latest_color is not None and node.latest_depth is not None:
            break
    
    if node.latest_color is None:
        print("错误: 未收到RGB数据")
        return
    
    h, w = node.latest_color.shape[:2]
    print(f"\n✓ 数据流正常 (图像尺寸: {w}x{h})")
    
    # 自动模式
    if args.auto_coords:
        print(f"\n自动模式: 从 {args.auto_coords} 读取坐标")
        with open(args.auto_coords) as f:
            for line in f:
                line = line.strip()
                if not line or line.startswith('#'):
                    continue
                try:
                    x, y = map(int, line.split(','))
                    node.add_target(x, y)
                    rclpy.spin_once(node, timeout_sec=0.1)
                except:
                    print(f"跳过无效行: {line}")
        
        node.save_capture()
        node.destroy_node()
        rclpy.shutdown()
        return
    
    # 交互模式
    print("\n=== 交互模式 ===")
    print("命令:")
    print("  add <x> <y>  - 添加目标点")
    print("  list         - 列出所有目标")
    print("  clear        - 清除所有目标")
    print("  save         - 保存当前帧")
    print("  info         - 显示图像信息")
    print("  quit         - 退出")
    print()
    
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            
            try:
                cmd = input(f"[{len(node.targets)} 个目标] > ").strip()
            except EOFError:
                break
            
            if not cmd:
                continue
            
            parts = cmd.split()
            action = parts[0].lower()
            
            if action in ['quit', 'q', 'exit']:
                break
            
            elif action == 'add' and len(parts) == 3:
                try:
                    x, y = int(parts[1]), int(parts[2])
                    node.add_target(x, y)
                except ValueError:
                    print("错误: 坐标必须是整数")
            
            elif action == 'list':
                if len(node.targets) == 0:
                    print("无目标点")
                else:
                    for t in node.targets:
                        print(f"#{t.id}: ({t.pixel_x},{t.pixel_y}) depth={t.depth:.3f}m")
            
            elif action == 'clear':
                node.targets.clear()
                node.next_target_id = 1
                print("✓ 已清除所有目标")
            
            elif action == 'save':
                node.save_capture()
            
            elif action == 'info':
                if node.latest_color is not None:
                    h, w = node.latest_color.shape[:2]
                    print(f"图像尺寸: {w}x{h}")
                    print(f"深度范围: {np.nanmin(node.latest_depth):.3f} ~ {np.nanmax(node.latest_depth):.3f}m")
            
            elif action == 'help':
                print("add <x> <y> - 添加目标")
                print("list        - 列出目标")
                print("clear       - 清除")
                print("save        - 保存")
                print("info        - 信息")
                print("quit        - 退出")
            
            else:
                print(f"未知命令: {action}，输入 help 查看帮助")
    
    except KeyboardInterrupt:
        pass
    
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
