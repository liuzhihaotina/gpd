#!/usr/bin/env python3
"""交互式RGB+深度捕捉工具 V2（增强版）

核心改进：
1. 时间同步：使用message_filters精确同步RGB和深度
2. 深度图优先：直接从aligned_depth计算3D坐标（比点云更可靠）
3. 多目标支持：可标记多个目标点（编号显示）
4. 深度可视化：实时热力图显示深度信息
5. 坐标转换：自动转换到机械臂基座坐标系
6. ROI提取：自动提取目标周围点云用于后续处理
7. 统计分析：显示目标区域深度统计（均值、方差、有效率）

依赖：
  pip install opencv-python numpy pyyaml
  apt install ros-humble-cv-bridge ros-humble-message-filters

用法：
  # 基本使用
  python3 interactive_capture_v2.py
  
  # 指定手眼标定文件（显示基座坐标）
  python3 interactive_capture_v2.py --camera-info ~/ros2_ws/src/peripherals/config/camera_info.yaml
  
  # 启用深度可视化
  python3 interactive_capture_v2.py --show-depth
  
  # 调整ROI大小（用于点云提取）
  python3 interactive_capture_v2.py --roi-size 50

交互：
  左键点击    - 添加目标标记
  右键点击    - 删除最近的标记
  空格键      - 保存当前帧（所有标记）
  d键         - 切换深度图显示
  c键         - 清除所有标记
  s键         - 显示统计信息
  +/-键       - 调整ROI大小
  q键         - 退出
"""
import sys
import argparse
from pathlib import Path
from datetime import datetime
import json
import numpy as np
import cv2
import yaml
from typing import Optional, List, Tuple, Dict
from dataclasses import dataclass, asdict

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
    from sensor_msgs.msg import Image, CameraInfo, PointCloud2
    from cv_bridge import CvBridge
    import message_filters
    import sensor_msgs_py.point_cloud2 as pc2
except ImportError as e:
    print(f"错误: 缺少ROS2依赖 - {e}", file=sys.stderr)
    print("请先 source /opt/ros/humble/setup.bash", file=sys.stderr)
    sys.exit(1)


@dataclass
class TargetPoint:
    """目标点数据结构"""
    id: int
    pixel_x: int
    pixel_y: int
    depth: float  # 米
    cam_x: float  # 相机坐标系
    cam_y: float
    cam_z: float
    base_x: Optional[float] = None  # 基座坐标系（如果有手眼标定）
    base_y: Optional[float] = None
    base_z: Optional[float] = None
    depth_stddev: Optional[float] = None  # ROI深度标准差
    depth_valid_ratio: Optional[float] = None  # ROI深度有效率
    
    def to_dict(self):
        return asdict(self)


class InteractiveCaptureV2(Node):
    def __init__(self, color_topic: str, depth_topic: str, camera_info_topic: str,
                 pc_topic: str, output_dir: str, camera_info_file: Optional[str] = None,
                 show_depth: bool = False, roi_size: int = 30):
        super().__init__('interactive_capture_v2')
        
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        
        self.bridge = CvBridge()
        self.show_depth = show_depth
        self.roi_size = roi_size
        
        # 数据缓存
        self.latest_color: Optional[np.ndarray] = None
        self.latest_depth: Optional[np.ndarray] = None
        self.latest_pc: Optional[PointCloud2] = None
        self.camera_matrix: Optional[np.ndarray] = None
        self.dist_coeffs: Optional[np.ndarray] = None
        self.hand_eye_matrix: Optional[np.ndarray] = None
        
        # 目标点列表
        self.targets: List[TargetPoint] = []
        self.next_target_id = 1
        
        # 显示控制
        self.display_image: Optional[np.ndarray] = None
        self.depth_colormap: Optional[np.ndarray] = None
        
        # 加载手眼标定
        if camera_info_file:
            self.load_camera_calibration(camera_info_file)
        
        # QoS配置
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
        
        # 订阅相机内参（latched）
        self.camera_info_sub = self.create_subscription(
            CameraInfo, camera_info_topic, self.camera_info_callback, latched_qos)
        
        # 订阅点云（用于ROI提取）
        self.pc_sub = self.create_subscription(
            PointCloud2, pc_topic, self.pc_callback, sensor_qos)
        
        # 时间同步订阅RGB和深度
        self.color_sub = message_filters.Subscriber(self, Image, color_topic, qos_profile=sensor_qos)
        self.depth_sub = message_filters.Subscriber(self, Image, depth_topic, qos_profile=sensor_qos)
        
        # 使用ApproximateTimeSynchronizer（D435i的aligned深度应该同步，但允许30ms误差）
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.color_sub, self.depth_sub],
            queue_size=10,
            slop=0.03  # 30ms tolerance
        )
        self.sync.registerCallback(self.synced_callback)
        
        self.get_logger().info("=== 交互式捕捉工具 V2 ===")
        self.get_logger().info(f"RGB话题: {color_topic}")
        self.get_logger().info(f"深度话题: {depth_topic}")
        self.get_logger().info(f"点云话题: {pc_topic}")
        self.get_logger().info(f"输出目录: {self.output_dir}")
        self.get_logger().info(f"ROI大小: {roi_size}px")
        if self.hand_eye_matrix is not None:
            self.get_logger().info("✓ 手眼标定已加载")
        self.print_help()
    
    def print_help(self):
        """打印操作说明"""
        self.get_logger().info("\n=== 操作说明 ===")
        self.get_logger().info("  左键点击   - 添加目标点")
        self.get_logger().info("  右键点击   - 删除最近的点")
        self.get_logger().info("  空格键     - 保存当前帧")
        self.get_logger().info("  d键        - 切换深度图显示")
        self.get_logger().info("  c键        - 清除所有标记")
        self.get_logger().info("  s键        - 显示统计信息")
        self.get_logger().info("  +/-键      - 调整ROI大小")
        self.get_logger().info("  h键        - 显示帮助")
        self.get_logger().info("  q键        - 退出")
    
    def load_camera_calibration(self, yaml_path: str):
        """加载相机内参和手眼标定"""
        try:
            with open(yaml_path, 'r') as f:
                data = yaml.safe_load(f)
            
            if 'hand_eye_matrix' in data:
                self.hand_eye_matrix = np.array(data['hand_eye_matrix']).reshape(4, 4)
                self.get_logger().info(f"手眼矩阵已加载: {yaml_path}")
            
            if 'camera_matrix' in data:
                self.camera_matrix = np.array(data['camera_matrix']).reshape(3, 3)
                self.get_logger().info("相机内参已从文件加载")
                
        except Exception as e:
            self.get_logger().warn(f"加载标定文件失败: {e}")
    
    def camera_info_callback(self, msg: CameraInfo):
        """接收相机内参（latched topic，只收一次）"""
        if self.camera_matrix is None:
            self.camera_matrix = np.array(msg.k).reshape(3, 3)
            self.dist_coeffs = np.array(msg.d)
            self.get_logger().info("相机内参已从camera_info接收")
            self.get_logger().info(f"  fx={self.camera_matrix[0,0]:.2f}, fy={self.camera_matrix[1,1]:.2f}")
            self.get_logger().info(f"  cx={self.camera_matrix[0,2]:.2f}, cy={self.camera_matrix[1,2]:.2f}")
    
    def synced_callback(self, color_msg: Image, depth_msg: Image):
        """同步接收RGB和深度图"""
        try:
            self.latest_color = self.bridge.imgmsg_to_cv2(color_msg, 'bgr8')
            # 深度图通常是16位无符号整数，单位mm或者32位浮点，单位m
            depth_raw = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')
            
            # 转换为米（如果是mm）
            if depth_raw.dtype == np.uint16:
                self.latest_depth = depth_raw.astype(np.float32) / 1000.0  # mm -> m
            else:
                self.latest_depth = depth_raw.astype(np.float32)
            
            # 处理无效深度（0或nan）
            self.latest_depth[self.latest_depth == 0] = np.nan
            
            self.update_display()
            
        except Exception as e:
            self.get_logger().error(f"图像转换失败: {e}")
    
    def pc_callback(self, msg: PointCloud2):
        """接收点云（用于ROI提取）"""
        self.latest_pc = msg
    
    def pixel_to_3d(self, px: int, py: int, depth: float) -> Optional[Tuple[float, float, float]]:
        """像素坐标+深度 -> 3D坐标（相机系）"""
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
    
    def cam_to_base(self, x: float, y: float, z: float) -> Optional[Tuple[float, float, float]]:
        """相机坐标系 -> 基座坐标系"""
        if self.hand_eye_matrix is None:
            return None
        
        p_cam = np.array([x, y, z, 1.0])
        p_base = self.hand_eye_matrix @ p_cam
        return (p_base[0], p_base[1], p_base[2])
    
    def get_depth_roi_stats(self, px: int, py: int) -> Tuple[float, float, float]:
        """获取ROI区域深度统计"""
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
        """添加目标点"""
        if self.latest_depth is None or self.camera_matrix is None:
            self.get_logger().warn("等待深度数据和相机内参...")
            return
        
        # 获取深度（中心点）
        h, w = self.latest_depth.shape
        if px < 0 or px >= w or py < 0 or py >= h:
            self.get_logger().warn(f"坐标超出范围: ({px}, {py})")
            return
        
        depth = self.latest_depth[py, px]
        
        # 如果中心点无效，尝试用邻域均值
        if np.isnan(depth) or depth <= 0:
            mean_depth, _, valid_ratio = self.get_depth_roi_stats(px, py)
            if valid_ratio > 0.5:
                depth = mean_depth
                self.get_logger().info(f"中心点深度无效，使用邻域均值: {depth:.3f}m")
            else:
                self.get_logger().warn("目标区域深度无效（可能是反光/黑色表面）")
                return
        
        # 计算3D坐标
        cam_coords = self.pixel_to_3d(px, py, depth)
        if cam_coords is None:
            return
        
        cam_x, cam_y, cam_z = cam_coords
        
        # 转换到基座坐标系
        base_coords = self.cam_to_base(cam_x, cam_y, cam_z)
        base_x = base_coords[0] if base_coords else None
        base_y = base_coords[1] if base_coords else None
        base_z = base_coords[2] if base_coords else None
        
        # 获取ROI统计
        mean_depth, std_depth, valid_ratio = self.get_depth_roi_stats(px, py)
        
        # 创建目标点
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
        
        # 打印信息
        self.get_logger().info(f"目标 #{target.id} 已添加:")
        self.get_logger().info(f"  像素: ({px}, {py})")
        self.get_logger().info(f"  深度: {depth:.3f}m (std={std_depth:.3f}m, valid={valid_ratio*100:.1f}%)")
        self.get_logger().info(f"  相机系: x={cam_x:.4f}, y={cam_y:.4f}, z={cam_z:.4f}")
        if base_coords:
            self.get_logger().info(f"  基座系: x={base_x:.4f}, y={base_y:.4f}, z={base_z:.4f}")
        
        self.update_display()
    
    def remove_nearest_target(self, px: int, py: int):
        """删除最近的目标点"""
        if len(self.targets) == 0:
            return
        
        # 找最近的目标
        min_dist = float('inf')
        nearest_idx = 0
        
        for i, target in enumerate(self.targets):
            dist = np.sqrt((target.pixel_x - px)**2 + (target.pixel_y - py)**2)
            if dist < min_dist:
                min_dist = dist
                nearest_idx = i
        
        removed = self.targets.pop(nearest_idx)
        self.get_logger().info(f"删除目标 #{removed.id}")
        self.update_display()
    
    def clear_targets(self):
        """清除所有目标"""
        count = len(self.targets)
        self.targets.clear()
        self.get_logger().info(f"已清除 {count} 个目标")
        self.update_display()
    
    def update_display(self):
        """更新显示画面"""
        if self.latest_color is None:
            return
        
        self.display_image = self.latest_color.copy()
        
        # 绘制所有目标点
        for target in self.targets:
            self.draw_target(self.display_image, target)
        
        # 绘制信息面板
        self.draw_info_panel(self.display_image)
        
        # 生成深度热力图
        if self.show_depth and self.latest_depth is not None:
            self.update_depth_colormap()
    
    def draw_target(self, img: np.ndarray, target: TargetPoint):
        """绘制单个目标标记"""
        x, y = target.pixel_x, target.pixel_y
        
        # 颜色随ID变化
        hue = (target.id * 30) % 180
        color_hsv = np.uint8([[[hue, 255, 255]]])
        color_bgr = cv2.cvtColor(color_hsv, cv2.COLOR_HSV2BGR)[0, 0]
        color = tuple(int(c) for c in color_bgr)
        
        # 绘制十字
        size = 25
        thickness = 2
        cv2.line(img, (x - size, y), (x + size, y), color, thickness)
        cv2.line(img, (x, y - size), (x, y + size), color, thickness)
        cv2.circle(img, (x, y), 8, color, -1)
        cv2.circle(img, (x, y), 8, (255, 255, 255), 1)
        
        # 绘制ROI框
        half = self.roi_size // 2
        cv2.rectangle(img, (x - half, y - half), (x + half, y + half), color, 1)
        
        # 绘制ID和深度
        text = f"#{target.id}"
        cv2.putText(img, text, (x + 15, y - 10),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
        
        depth_text = f"{target.depth:.3f}m"
        cv2.putText(img, depth_text, (x + 15, y + 10),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
    
    def draw_info_panel(self, img: np.ndarray):
        """绘制信息面板"""
        h, w = img.shape[:2]
        
        # 半透明背景
        overlay = img.copy()
        cv2.rectangle(overlay, (5, 5), (w - 5, 100), (0, 0, 0), -1)
        cv2.addWeighted(overlay, 0.6, img, 0.4, 0, img)
        
        # 操作提示
        y = 25
        cv2.putText(img, "L-Click: Add | R-Click: Del | Space: Save | D: Depth | C: Clear | Q: Quit",
                   (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        
        # 状态信息
        y += 25
        depth_status = "OK" if self.latest_depth is not None else "Wait..."
        pc_status = "OK" if self.latest_pc is not None else "Wait..."
        calib_status = "OK" if self.hand_eye_matrix is not None else "None"
        
        status_text = f"RGB: OK | Depth: {depth_status} | PC: {pc_status} | Calib: {calib_status}"
        status_color = (0, 255, 0) if self.latest_depth is not None else (0, 165, 255)
        cv2.putText(img, status_text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, status_color, 1)
        
        # 目标计数
        y += 25
        cv2.putText(img, f"Targets: {len(self.targets)} | ROI: {self.roi_size}px",
                   (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        
        # 深度显示模式
        if self.show_depth:
            y += 25
            cv2.putText(img, "Depth View: ON (press D to toggle)",
                       (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
    
    def update_depth_colormap(self):
        """生成深度热力图"""
        if self.latest_depth is None:
            return
        
        # 归一化到0-255（忽略nan和过大值）
        depth_vis = self.latest_depth.copy()
        valid_mask = ~np.isnan(depth_vis) & (depth_vis > 0) & (depth_vis < 3.0)
        
        if not valid_mask.any():
            return
        
        depth_normalized = np.zeros_like(depth_vis, dtype=np.uint8)
        
        # 使用0.1-1.5m作为显示范围
        depth_clipped = np.clip(depth_vis, 0.1, 1.5)
        depth_range = depth_clipped[valid_mask]
        
        vmin, vmax = np.percentile(depth_range, [5, 95])
        depth_normalized[valid_mask] = ((depth_clipped[valid_mask] - vmin) / (vmax - vmin) * 255).astype(np.uint8)
        
        # 应用颜色映射（TURBO效果好）
        self.depth_colormap = cv2.applyColorMap(depth_normalized, cv2.COLORMAP_TURBO)
        
        # 将无效区域设为黑色
        self.depth_colormap[~valid_mask] = [0, 0, 0]
        
        # 叠加目标标记
        for target in self.targets:
            x, y = target.pixel_x, target.pixel_y
            cv2.circle(self.depth_colormap, (x, y), 8, (255, 255, 255), -1)
            cv2.circle(self.depth_colormap, (x, y), 10, (0, 0, 0), 2)
    
    def show_statistics(self):
        """显示统计信息"""
        if len(self.targets) == 0:
            self.get_logger().info("没有目标点")
            return
        
        self.get_logger().info(f"\n=== 统计信息 ({len(self.targets)}个目标) ===")
        
        depths = [t.depth for t in self.targets]
        self.get_logger().info(f"深度范围: {min(depths):.3f} ~ {max(depths):.3f}m")
        self.get_logger().info(f"深度均值: {np.mean(depths):.3f}m")
        
        if self.targets[0].base_x is not None:
            base_xs = [t.base_x for t in self.targets]
            base_ys = [t.base_y for t in self.targets]
            base_zs = [t.base_z for t in self.targets]
            self.get_logger().info(f"基座X范围: {min(base_xs):.3f} ~ {max(base_xs):.3f}m")
            self.get_logger().info(f"基座Y范围: {min(base_ys):.3f} ~ {max(base_ys):.3f}m")
            self.get_logger().info(f"基座Z范围: {min(base_zs):.3f} ~ {max(base_zs):.3f}m")
        
        # 深度质量
        avg_std = np.mean([t.depth_stddev for t in self.targets if t.depth_stddev])
        avg_valid = np.mean([t.depth_valid_ratio for t in self.targets if t.depth_valid_ratio])
        self.get_logger().info(f"平均深度标准差: {avg_std:.3f}m")
        self.get_logger().info(f"平均深度有效率: {avg_valid*100:.1f}%")
    
    def save_capture(self) -> bool:
        """保存当前帧"""
        if self.latest_color is None or self.latest_depth is None:
            self.get_logger().warn("等待RGB和深度数据...")
            return False
        
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        base_name = f"capture_{timestamp}"
        
        # 保存RGB（带标记）
        img_path = self.output_dir / f"{base_name}.png"
        cv2.imwrite(str(img_path), self.display_image)
        self.get_logger().info(f"✓ RGB: {img_path}")
        
        # 保存原始RGB
        img_raw_path = self.output_dir / f"{base_name}_raw.png"
        cv2.imwrite(str(img_raw_path), self.latest_color)
        
        # 保存深度图（16位PNG，单位mm）
        depth_path = self.output_dir / f"{base_name}_depth.png"
        depth_mm = (self.latest_depth * 1000).astype(np.uint16)
        depth_mm[np.isnan(self.latest_depth)] = 0
        cv2.imwrite(str(depth_path), depth_mm)
        self.get_logger().info(f"✓ 深度: {depth_path}")
        
        # 保存深度热力图
        if self.depth_colormap is not None:
            colormap_path = self.output_dir / f"{base_name}_depth_colormap.png"
            cv2.imwrite(str(colormap_path), self.depth_colormap)
        
        # 保存点云（如果有）
        pcd_saved = False
        if self.latest_pc is not None:
            pcd_path = self.output_dir / f"{base_name}.pcd"
            if self.save_pointcloud(pcd_path):
                self.get_logger().info(f"✓ 点云: {pcd_path}")
                pcd_saved = True
        
        # 保存ROI点云（每个目标）
        roi_clouds = {}
        for target in self.targets:
            roi_pcd_path = self.output_dir / f"{base_name}_target{target.id}_roi.pcd"
            if self.save_roi_pointcloud(target, roi_pcd_path):
                roi_clouds[target.id] = f"{base_name}_target{target.id}_roi.pcd"
        
        # 保存元数据
        metadata = {
            'timestamp': timestamp,
            'datetime': datetime.now().isoformat(),
            'files': {
                'rgb': f"{base_name}.png",
                'rgb_raw': f"{base_name}_raw.png",
                'depth': f"{base_name}_depth.png",
                'depth_colormap': f"{base_name}_depth_colormap.png" if self.depth_colormap is not None else None,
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
            'roi_pointclouds': roi_clouds
        }
        
        json_path = self.output_dir / f"{base_name}.json"
        with open(json_path, 'w') as f:
            json.dump(metadata, f, indent=2)
        self.get_logger().info(f"✓ 元数据: {json_path}")
        
        self.get_logger().info(f"\n=== 保存完成: {len(self.targets)} 个目标 ===\n")
        return True
    
    def save_pointcloud(self, pcd_path: Path) -> bool:
        """保存完整点云"""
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
                    else:
                        x, y, z = point[:3]
                        f.write(f"{x:.6f} {y:.6f} {z:.6f} 0\n")
            
            return True
            
        except Exception as e:
            self.get_logger().error(f"保存点云失败: {e}")
            return False
    
    def save_roi_pointcloud(self, target: TargetPoint, pcd_path: Path) -> bool:
        """保存目标ROI区域的点云"""
        if self.latest_pc is None or self.latest_pc.width == 0:
            return False
        
        try:
            # 提取ROI
            width = self.latest_pc.width
            height = self.latest_pc.height
            
            half = self.roi_size // 2
            x1 = max(0, target.pixel_x - half)
            x2 = min(width, target.pixel_x + half)
            y1 = max(0, target.pixel_y - half)
            y2 = min(height, target.pixel_y + half)
            
            roi_points = []
            for y in range(y1, y2):
                for x in range(x1, x2):
                    points_list = list(pc2.read_points(
                        self.latest_pc,
                        field_names=['x', 'y', 'z', 'rgb'],
                        skip_nans=True,
                        uvs=[(x, y)]
                    ))
                    if points_list:
                        roi_points.append(points_list[0])
            
            if len(roi_points) == 0:
                return False
            
            with open(pcd_path, 'w') as f:
                f.write("# .PCD v0.7\n")
                f.write("VERSION 0.7\n")
                f.write("FIELDS x y z rgb\n")
                f.write("SIZE 4 4 4 4\n")
                f.write("TYPE F F F U\n")
                f.write("COUNT 1 1 1 1\n")
                f.write(f"WIDTH {len(roi_points)}\n")
                f.write("HEIGHT 1\n")
                f.write("VIEWPOINT 0 0 0 1 0 0 0\n")
                f.write(f"POINTS {len(roi_points)}\n")
                f.write("DATA ascii\n")
                
                for point in roi_points:
                    if len(point) >= 4:
                        x, y, z, rgb = point[:4]
                        rgb_int = int(rgb) if not np.isnan(rgb) else 0
                        f.write(f"{x:.6f} {y:.6f} {z:.6f} {rgb_int}\n")
            
            return True
            
        except Exception as e:
            self.get_logger().error(f"保存ROI点云失败: {e}")
            return False
    
    def mouse_callback(self, event, x, y, flags, param):
        """鼠标回调"""
        if event == cv2.EVENT_LBUTTONDOWN:
            self.add_target(x, y)
        elif event == cv2.EVENT_RBUTTONDOWN:
            self.remove_nearest_target(x, y)
    
    def run(self):
        """主循环"""
        window_name = "Interactive Capture V2"
        cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(window_name, 1280, 720)
        cv2.setMouseCallback(window_name, self.mouse_callback)
        
        depth_window = "Depth View"
        if self.show_depth:
            cv2.namedWindow(depth_window, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(depth_window, 1280, 720)
        
        self.get_logger().info("等待数据流...")
        
        rate = self.create_rate(30)
        
        try:
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.01)
                
                if self.display_image is not None:
                    cv2.imshow(window_name, self.display_image)
                
                if self.show_depth and self.depth_colormap is not None:
                    cv2.imshow(depth_window, self.depth_colormap)
                
                key = cv2.waitKey(1) & 0xFF
                
                if key == ord(' '):
                    self.save_capture()
                
                elif key == ord('d') or key == ord('D'):
                    self.show_depth = not self.show_depth
                    if self.show_depth:
                        cv2.namedWindow(depth_window, cv2.WINDOW_NORMAL)
                        cv2.resizeWindow(depth_window, 1280, 720)
                        self.get_logger().info("深度显示: 开启")
                    else:
                        cv2.destroyWindow(depth_window)
                        self.get_logger().info("深度显示: 关闭")
                
                elif key == ord('c') or key == ord('C'):
                    self.clear_targets()
                
                elif key == ord('s') or key == ord('S'):
                    self.show_statistics()
                
                elif key == ord('h') or key == ord('H'):
                    self.print_help()
                
                elif key == ord('+') or key == ord('='):
                    self.roi_size = min(200, self.roi_size + 10)
                    self.get_logger().info(f"ROI大小: {self.roi_size}px")
                    self.update_display()
                
                elif key == ord('-') or key == ord('_'):
                    self.roi_size = max(10, self.roi_size - 10)
                    self.get_logger().info(f"ROI大小: {self.roi_size}px")
                    self.update_display()
                
                elif key == ord('q') or key == ord('Q'):
                    break
                
                rate.sleep()
        
        except KeyboardInterrupt:
            pass
        
        finally:
            cv2.destroyAllWindows()
            self.get_logger().info("退出")


def main():
    parser = argparse.ArgumentParser(
        description="交互式RGB+深度捕捉工具 V2（增强版）",
        formatter_class=argparse.RawDescriptionHelpFormatter
    )
    
    parser.add_argument('--color-topic',
                       default='/camera/camera/color/image_raw',
                       help='RGB图像话题')
    parser.add_argument('--depth-topic',
                       default='/camera/camera/aligned_depth_to_color/image_raw',
                       help='对齐的深度图话题')
    parser.add_argument('--camera-info-topic',
                       default='/camera/camera/color/camera_info',
                       help='相机内参话题')
    parser.add_argument('--pc-topic',
                       default='/camera/camera/depth/color/points',
                       help='点云话题（用于ROI提取）')
    parser.add_argument('--camera-info',
                       help='手眼标定YAML文件路径')
    parser.add_argument('--output', '-o',
                       default='./captured_data',
                       help='输出目录')
    parser.add_argument('--show-depth',
                       action='store_true',
                       help='启动时显示深度图')
    parser.add_argument('--roi-size',
                       type=int,
                       default=30,
                       help='ROI大小（像素）')
    
    args = parser.parse_args()
    
    rclpy.init()
    node = InteractiveCaptureV2(
        color_topic=args.color_topic,
        depth_topic=args.depth_topic,
        camera_info_topic=args.camera_info_topic,
        pc_topic=args.pc_topic,
        output_dir=args.output,
        camera_info_file=args.camera_info,
        show_depth=args.show_depth,
        roi_size=args.roi_size
    )
    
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
