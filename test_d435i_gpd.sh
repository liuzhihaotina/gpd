#!/bin/bash
# D435i + GPD 快速测试脚本
# 用途: 木块放好后，一键采集+检测

set -e

echo "=== D435i + GPD 测试流程 ==="
echo ""
echo "前置条件:"
echo "  1. D435i 驱动已启动 (bash /ws/docs/D435i/scripts/start_d435i.sh)"
echo "  2. 木块已放置在相机视野中 (距离 17-40cm)"
echo ""
read -p "确认继续? [Y/n] " -n 1 -r
echo
if [[ ! $REPLY =~ ^[Yy]$ ]] && [[ -n $REPLY ]]; then
    exit 0
fi

# 清理旧数据
TEST_DIR=/tmp/d435i_gpd_test
rm -rf "$TEST_DIR"
mkdir -p "$TEST_DIR"

# 1. 采集点云
echo ""
echo "=== 1/4 采集点云 (3秒) ==="
export ROS_DOMAIN_ID=0
source /opt/ros/humble/setup.bash
source /ws/deptrum_ws/install/setup.bash

timeout 3 ros2 run aurora930_ros2_pcd_bridge pc2_to_pcd_node \
  --ros-args \
  -p topic_name:=/camera/camera/depth/color/points \
  -p output_dir:="$TEST_DIR" \
  -p save_every_frame:=true \
  -p save_image:=false \
  -p enable_filtering:=true \
  -p voxel_leaf:=0.003 \
  -p enable_crop:=true \
  -p crop_min_z:=0.15 \
  -p crop_max_z:=0.80 \
  || true

sleep 0.5

# 找最新 PCD
PCD=$(ls -t "$TEST_DIR"/*.pcd 2>/dev/null | head -1)
if [[ -z "$PCD" ]]; then
    echo "错误: 未采集到 PCD 文件"
    echo "检查:"
    echo "  - D435i 驱动是否运行: ros2 node list | grep camera"
    echo "  - topic 是否发布: ros2 topic hz /camera/camera/depth/color/points"
    exit 1
fi

echo "采集到: $PCD"

# 2. 点云质量检查
echo ""
echo "=== 2/4 点云质量 ==="
python3 - "$PCD" <<'EOF'
import sys
import numpy as np

def load_xyz(path):
    with open(path, "rb") as f:
        npts = 0
        while True:
            line = f.readline()
            if not line:
                break
            if line.startswith(b"POINTS"):
                npts = int(line.split()[1])
            if line.startswith(b"DATA"):
                break
        raw = f.read()
    if npts == 0:
        return np.empty((0, 3))
    stride = len(raw) // npts
    if stride < 12:
        raise ValueError(f"unexpected stride {stride}")
    buf = np.frombuffer(raw[:npts * stride], dtype=np.uint8).reshape(npts, stride)
    xyz = buf[:, :12].copy().view(np.float32).reshape(npts, 3).astype(np.float64)
    return xyz[np.isfinite(xyz).all(axis=1)]

pts = load_xyz(sys.argv[1])
print(f"总点数: {len(pts)}")
if len(pts) > 0:
    z = pts[:, 2]
    print(f"深度范围: {z.min():.3f} ~ {z.max():.3f} m")
    near = pts[(z > 0.15) & (z < 0.50)]
    print(f"工作距离(0.15-0.50m): {len(near)} 点")
EOF

# 3. 分割检查
echo ""
echo "=== 3/4 物体分割 ==="
python3 /ws/aurora930_ros2_pcd_bridge/segment_object.py "$PCD" 2>&1 | tail -20

# 4. GPD 检测
echo ""
echo "=== 4/4 GPD 抓取检测 ==="
cd /ws
bash aurora930_ros2_pcd_bridge/run_grasp.sh --pcd "$PCD" --num 5 2>&1 | tail -30

echo ""
echo "=== 完成 ==="
echo "点云: $PCD"
echo "可视化: /ws/gpd_screenshots/grasp_best.png"
echo ""
echo "如果 GPD 检测到 0 个抓取:"
echo "  - 检查木块是否在 0.15-0.50m 距离内"
echo "  - 查看分割结果中 gripper_ok=True 的物体点数是否 > 50"
echo "  - 调整照明/木块摆放"
