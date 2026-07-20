#!/usr/bin/env python3
"""诊断 ArmPi Ultra 工作空间和抓取点可达性。

用法:
    python3 diagnose_workspace.py \
        --grasp-point 0.1 0.2 0.05 \
        --table-height 0.03

检查抓取点(基座系)是否在合理工作空间内。
"""
import argparse
import math


def check_reachability(x, y, z, table_z=0.03):
    """粗略检查 (x,y,z) 对 ArmPi Ultra 是否可达。"""
    # ArmPi Ultra 大致工作空间(基于 5 关节小臂经验值):
    # - 水平半径: 0.05 ~ 0.30m 左右
    # - 高度: -0.05 ~ 0.25m (基座为原点)
    # - 这只是粗估，实际还看 pitch 角度
    
    r = math.hypot(x, y)
    
    issues = []
    warnings = []
    
    # 检查高度
    if z < -0.05:
        issues.append(f"z={z:.3f}m 太低(基座下方)，不可达")
    elif z > 0.25:
        issues.append(f"z={z:.3f}m 太高，超出工作空间上界(~0.25m)")
    elif z > 0.20:
        warnings.append(f"z={z:.3f}m 接近上界，可能 IK 无解或奇异")
    
    # 检查水平距离
    if r < 0.05:
        warnings.append(f"水平距离 r={r:.3f}m 太近基座，可能奇异")
    elif r > 0.30:
        issues.append(f"水平距离 r={r:.3f}m 太远，超出臂展(~0.30m)")
    elif r > 0.25:
        warnings.append(f"水平距离 r={r:.3f}m 接近极限，可能 IK 无解")
    
    # 合理性检查: 抓桌面物体，z 应接近桌面高度
    if abs(z - table_z) > 0.15:
        warnings.append(
            f"z={z:.3f}m 与桌面高度 {table_z:.3f}m 相差 {abs(z-table_z):.3f}m，"
            "如果抓桌面物体，这不合理"
        )
    
    return issues, warnings


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                  formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--grasp-point", nargs=3, type=float, required=True,
                    metavar=("x", "y", "z"),
                    help="抓取点基座系坐标(m)")
    ap.add_argument("--table-height", type=float, default=0.03,
                    help="桌面相对基座高度(m)，默认 0.03m")
    args = ap.parse_args()
    
    x, y, z = args.grasp_point
    table_z = args.table_height
    
    print(f"抓取点基座系: x={x:.4f}m, y={y:.4f}m, z={z:.4f}m")
    print(f"桌面高度: {table_z:.4f}m")
    print(f"水平距离: {math.hypot(x, y):.4f}m")
    print()
    
    issues, warnings = check_reachability(x, y, z, table_z)
    
    if issues:
        print("\033[1;31m致命问题(IK 必然无解):\033[0m")
        for msg in issues:
            print(f"  ✗ {msg}")
        print()
    
    if warnings:
        print("\033[1;33m警告(可能有问题):\033[0m")
        for msg in warnings:
            print(f"  ⚠ {msg}")
        print()
    
    if not issues and not warnings:
        print("\033[1;32m✓ 抓取点看起来在合理工作空间内\033[0m")
    
    # 建议
    print("建议:")
    if z > 0.20:
        print(f"  1. z={z:.3f}m 太高。检查 endpoint 位姿是否正确(相机应朝下拍桌面)")
        print("  2. 重新运行 gpd_pose_to_arm.py，确认用了正确的 --endpoint-pose")
    elif not issues:
        print("  抓取点高度合理。若仍 IK 无解，可能是:")
        print("    - pitch 角度超限(检查 pitch_range)")
        print("    - 水平距离 + pitch 组合导致奇异")
        print("    - 机械臂当前姿态 current_pulse 导致局部不可达")


if __name__ == "__main__":
    main()
