#!/usr/bin/env python3
"""批量处理捕捉数据 - 分析和可视化工具

功能：
1. 解析所有捕捉的JSON元数据
2. 统计分析（深度范围、坐标分布、质量评估）
3. 生成可视化报告（散点图、热力图）
4. 导出CSV格式（用于后续处理）
5. 生成训练数据集（用于机器学习）

用法：
  # 分析指定目录的所有捕捉
  python3 analyze_captures.py ./captured_data
  
  # 生成详细报告
  python3 analyze_captures.py ./captured_data --report
  
  # 导出CSV
  python3 analyze_captures.py ./captured_data --export targets.csv
  
  # 过滤深度范围
  python3 analyze_captures.py ./captured_data --min-depth 0.2 --max-depth 0.8
  
  # 生成可视化
  python3 analyze_captures.py ./captured_data --visualize
"""
import sys
import json
import argparse
from pathlib import Path
from typing import List, Dict, Optional
from dataclasses import dataclass
import numpy as np

# 可选依赖
try:
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d import Axes3D
    HAS_MATPLOTLIB = True
except ImportError:
    HAS_MATPLOTLIB = False
    print("提示: 安装matplotlib可启用可视化功能", file=sys.stderr)
    print("  pip install matplotlib", file=sys.stderr)

try:
    import pandas as pd
    HAS_PANDAS = True
except ImportError:
    HAS_PANDAS = False


@dataclass
class TargetStats:
    """目标点统计"""
    total_captures: int
    total_targets: int
    depth_mean: float
    depth_std: float
    depth_min: float
    depth_max: float
    cam_x_range: tuple
    cam_y_range: tuple
    cam_z_range: tuple
    base_x_range: Optional[tuple] = None
    base_y_range: Optional[tuple] = None
    base_z_range: Optional[tuple] = None
    avg_depth_stddev: Optional[float] = None
    avg_valid_ratio: Optional[float] = None


def load_captures(data_dir: Path, min_depth: float = 0.0, max_depth: float = 10.0) -> List[Dict]:
    """加载所有捕捉数据"""
    captures = []
    
    json_files = sorted(data_dir.glob("capture_*.json"))
    
    if len(json_files) == 0:
        print(f"错误: {data_dir} 中没有找到捕捉文件", file=sys.stderr)
        return []
    
    print(f"找到 {len(json_files)} 个捕捉文件")
    
    for json_file in json_files:
        try:
            with open(json_file) as f:
                data = json.load(f)
            
            # 过滤目标点
            if 'targets' in data:
                filtered_targets = []
                for target in data['targets']:
                    depth = target.get('depth', 0)
                    if min_depth <= depth <= max_depth:
                        filtered_targets.append(target)
                
                if filtered_targets:
                    data['targets'] = filtered_targets
                    captures.append(data)
        
        except Exception as e:
            print(f"警告: 加载 {json_file.name} 失败: {e}", file=sys.stderr)
    
    print(f"成功加载 {len(captures)} 个有效捕捉")
    return captures


def compute_statistics(captures: List[Dict]) -> TargetStats:
    """计算统计信息"""
    all_targets = []
    for capture in captures:
        all_targets.extend(capture.get('targets', []))
    
    if len(all_targets) == 0:
        print("错误: 没有目标点数据", file=sys.stderr)
        sys.exit(1)
    
    depths = [t['depth'] for t in all_targets]
    cam_xs = [t['cam_x'] for t in all_targets]
    cam_ys = [t['cam_y'] for t in all_targets]
    cam_zs = [t['cam_z'] for t in all_targets]
    
    # 基座坐标（如果有）
    has_base = all_targets[0].get('base_x') is not None
    if has_base:
        base_xs = [t['base_x'] for t in all_targets if t.get('base_x') is not None]
        base_ys = [t['base_y'] for t in all_targets if t.get('base_y') is not None]
        base_zs = [t['base_z'] for t in all_targets if t.get('base_z') is not None]
        base_x_range = (min(base_xs), max(base_xs)) if base_xs else None
        base_y_range = (min(base_ys), max(base_ys)) if base_ys else None
        base_z_range = (min(base_zs), max(base_zs)) if base_zs else None
    else:
        base_x_range = base_y_range = base_z_range = None
    
    # 深度质量
    depth_stddevs = [t['depth_stddev'] for t in all_targets if t.get('depth_stddev') is not None]
    valid_ratios = [t['depth_valid_ratio'] for t in all_targets if t.get('depth_valid_ratio') is not None]
    
    stats = TargetStats(
        total_captures=len(captures),
        total_targets=len(all_targets),
        depth_mean=float(np.mean(depths)),
        depth_std=float(np.std(depths)),
        depth_min=float(np.min(depths)),
        depth_max=float(np.max(depths)),
        cam_x_range=(float(np.min(cam_xs)), float(np.max(cam_xs))),
        cam_y_range=(float(np.min(cam_ys)), float(np.max(cam_ys))),
        cam_z_range=(float(np.min(cam_zs)), float(np.max(cam_zs))),
        base_x_range=base_x_range,
        base_y_range=base_y_range,
        base_z_range=base_z_range,
        avg_depth_stddev=float(np.mean(depth_stddevs)) if depth_stddevs else None,
        avg_valid_ratio=float(np.mean(valid_ratios)) if valid_ratios else None
    )
    
    return stats


def print_report(stats: TargetStats):
    """打印详细报告"""
    print("\n" + "="*60)
    print("捕捉数据分析报告".center(60))
    print("="*60)
    
    print(f"\n总体统计:")
    print(f"  捕捉次数: {stats.total_captures}")
    print(f"  目标点数: {stats.total_targets}")
    print(f"  平均每次: {stats.total_targets / stats.total_captures:.1f} 个目标")
    
    print(f"\n深度分析:")
    print(f"  均值: {stats.depth_mean:.3f} m")
    print(f"  标准差: {stats.depth_std:.3f} m")
    print(f"  范围: {stats.depth_min:.3f} ~ {stats.depth_max:.3f} m")
    print(f"  变异系数: {stats.depth_std / stats.depth_mean * 100:.1f}%")
    
    if stats.avg_depth_stddev is not None:
        print(f"\n深度质量:")
        print(f"  平均ROI标准差: {stats.avg_depth_stddev:.3f} m")
        print(f"  平均有效率: {stats.avg_valid_ratio*100:.1f}%")
        
        if stats.avg_depth_stddev < 0.005:
            quality = "优秀 ✓"
        elif stats.avg_depth_stddev < 0.010:
            quality = "良好 ○"
        else:
            quality = "一般 △"
        print(f"  质量评级: {quality}")
    
    print(f"\n相机坐标系范围:")
    print(f"  X: {stats.cam_x_range[0]:.3f} ~ {stats.cam_x_range[1]:.3f} m (span: {stats.cam_x_range[1]-stats.cam_x_range[0]:.3f}m)")
    print(f"  Y: {stats.cam_y_range[0]:.3f} ~ {stats.cam_y_range[1]:.3f} m (span: {stats.cam_y_range[1]-stats.cam_y_range[0]:.3f}m)")
    print(f"  Z: {stats.cam_z_range[0]:.3f} ~ {stats.cam_z_range[1]:.3f} m (span: {stats.cam_z_range[1]-stats.cam_z_range[0]:.3f}m)")
    
    if stats.base_x_range is not None:
        print(f"\n基座坐标系范围:")
        print(f"  X: {stats.base_x_range[0]:.3f} ~ {stats.base_x_range[1]:.3f} m")
        print(f"  Y: {stats.base_y_range[0]:.3f} ~ {stats.base_y_range[1]:.3f} m")
        print(f"  Z: {stats.base_z_range[0]:.3f} ~ {stats.base_z_range[1]:.3f} m")
    
    print("\n" + "="*60)


def export_csv(captures: List[Dict], output_path: str):
    """导出为CSV"""
    if not HAS_PANDAS:
        print("错误: 需要pandas库", file=sys.stderr)
        print("  pip install pandas", file=sys.stderr)
        return
    
    rows = []
    for capture in captures:
        timestamp = capture.get('timestamp', '')
        for target in capture.get('targets', []):
            row = {
                'capture_timestamp': timestamp,
                'target_id': target['id'],
                'pixel_x': target['pixel_x'],
                'pixel_y': target['pixel_y'],
                'depth': target['depth'],
                'cam_x': target['cam_x'],
                'cam_y': target['cam_y'],
                'cam_z': target['cam_z'],
                'base_x': target.get('base_x'),
                'base_y': target.get('base_y'),
                'base_z': target.get('base_z'),
                'depth_stddev': target.get('depth_stddev'),
                'depth_valid_ratio': target.get('depth_valid_ratio')
            }
            rows.append(row)
    
    df = pd.DataFrame(rows)
    df.to_csv(output_path, index=False)
    print(f"✓ 已导出 {len(rows)} 个目标点到: {output_path}")


def visualize(captures: List[Dict], output_dir: Path):
    """生成可视化"""
    if not HAS_MATPLOTLIB:
        print("错误: 需要matplotlib库", file=sys.stderr)
        print("  pip install matplotlib", file=sys.stderr)
        return
    
    all_targets = []
    for capture in captures:
        all_targets.extend(capture.get('targets', []))
    
    # 1. 3D散点图（相机坐标系）
    fig = plt.figure(figsize=(12, 5))
    
    ax1 = fig.add_subplot(121, projection='3d')
    xs = [t['cam_x'] for t in all_targets]
    ys = [t['cam_y'] for t in all_targets]
    zs = [t['cam_z'] for t in all_targets]
    depths = [t['depth'] for t in all_targets]
    
    scatter = ax1.scatter(xs, ys, zs, c=depths, cmap='viridis', s=50)
    ax1.set_xlabel('X (m)')
    ax1.set_ylabel('Y (m)')
    ax1.set_zlabel('Z (m)')
    ax1.set_title('目标点分布（相机坐标系）')
    plt.colorbar(scatter, ax=ax1, label='深度 (m)')
    
    # 2. 基座坐标系（如果有）
    if all_targets[0].get('base_x') is not None:
        ax2 = fig.add_subplot(122, projection='3d')
        base_xs = [t['base_x'] for t in all_targets if t.get('base_x')]
        base_ys = [t['base_y'] for t in all_targets if t.get('base_y')]
        base_zs = [t['base_z'] for t in all_targets if t.get('base_z')]
        
        scatter2 = ax2.scatter(base_xs, base_ys, base_zs, c=depths, cmap='plasma', s=50)
        ax2.set_xlabel('X (m)')
        ax2.set_ylabel('Y (m)')
        ax2.set_zlabel('Z (m)')
        ax2.set_title('目标点分布（基座坐标系）')
        plt.colorbar(scatter2, ax=ax2, label='深度 (m)')
    
    plt.tight_layout()
    vis_path = output_dir / "visualization_3d.png"
    plt.savefig(vis_path, dpi=150)
    print(f"✓ 3D可视化已保存: {vis_path}")
    
    # 3. 深度质量分析
    if all_targets[0].get('depth_stddev') is not None:
        fig2, axes = plt.subplots(1, 2, figsize=(12, 4))
        
        stddevs = [t['depth_stddev'] for t in all_targets if t.get('depth_stddev')]
        valid_ratios = [t['depth_valid_ratio'] for t in all_targets if t.get('depth_valid_ratio')]
        
        axes[0].hist(stddevs, bins=20, edgecolor='black')
        axes[0].set_xlabel('深度标准差 (m)')
        axes[0].set_ylabel('数量')
        axes[0].set_title('ROI深度质量分布')
        axes[0].axvline(0.005, color='g', linestyle='--', label='优秀阈值')
        axes[0].axvline(0.010, color='orange', linestyle='--', label='良好阈值')
        axes[0].legend()
        
        axes[1].hist([r*100 for r in valid_ratios], bins=20, edgecolor='black')
        axes[1].set_xlabel('有效率 (%)')
        axes[1].set_ylabel('数量')
        axes[1].set_title('ROI深度有效率分布')
        axes[1].axvline(90, color='g', linestyle='--', label='良好阈值')
        axes[1].legend()
        
        plt.tight_layout()
        quality_path = output_dir / "visualization_quality.png"
        plt.savefig(quality_path, dpi=150)
        print(f"✓ 质量分析已保存: {quality_path}")


def main():
    parser = argparse.ArgumentParser(
        description="批量处理捕捉数据 - 分析和可视化工具",
        formatter_class=argparse.RawDescriptionHelpFormatter
    )
    
    parser.add_argument('data_dir', help='捕捉数据目录')
    parser.add_argument('--report', action='store_true', help='生成详细报告')
    parser.add_argument('--export', metavar='CSV_PATH', help='导出CSV文件')
    parser.add_argument('--visualize', action='store_true', help='生成可视化')
    parser.add_argument('--min-depth', type=float, default=0.0, help='最小深度过滤')
    parser.add_argument('--max-depth', type=float, default=10.0, help='最大深度过滤')
    
    args = parser.parse_args()
    
    data_dir = Path(args.data_dir)
    if not data_dir.exists():
        print(f"错误: 目录不存在: {data_dir}", file=sys.stderr)
        sys.exit(1)
    
    # 加载数据
    captures = load_captures(data_dir, args.min_depth, args.max_depth)
    if not captures:
        sys.exit(1)
    
    # 计算统计
    stats = compute_statistics(captures)
    
    # 打印报告
    if args.report or (not args.export and not args.visualize):
        print_report(stats)
    
    # 导出CSV
    if args.export:
        export_csv(captures, args.export)
    
    # 生成可视化
    if args.visualize:
        visualize(captures, data_dir)


if __name__ == '__main__':
    main()
