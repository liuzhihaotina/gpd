#!/bin/bash
# D435i 交互式捕捉工具 - 快速启动脚本
# 功能：显示RGB画面，点击标记目标，空格保存RGB+点云

set -e

# 颜色输出
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

echo -e "${GREEN}=== D435i 交互式捕捉工具 ===${NC}"
echo ""

# 检查ROS2环境
if ! command -v ros2 &> /dev/null; then
    echo -e "${RED}错误: 找不到 ros2 命令${NC}"
    echo "请先执行: source /opt/ros/humble/setup.bash"
    exit 1
fi

# 检查D435i是否在运行
echo "检查相机节点..."
if ! ros2 node list 2>/dev/null | grep -q "camera"; then
    echo -e "${YELLOW}警告: 未检测到相机节点${NC}"
    echo "请先启动D435i相机："
    echo "  bash docs/D435i/scripts/start_d435i.sh"
    echo ""
    read -p "按Enter继续，或Ctrl+C退出: "
fi

# 设置默认输出目录
OUTPUT_DIR="${1:-./captured_data}"
mkdir -p "$OUTPUT_DIR"

echo ""
echo -e "${GREEN}输出目录:${NC} $OUTPUT_DIR"
echo ""
echo -e "${YELLOW}操作说明:${NC}"
echo "  - 鼠标左键点击: 标记目标位置"
echo "  - 空格键: 保存当前帧（RGB + 点云 + 目标坐标）"
echo "  - R键: 清除标记"
echo "  - Q键: 退出"
echo ""
echo "按任意键启动..."
read -n 1 -s

# 启动捕捉工具
cd ~/gpd 2>/dev/null || cd "$(dirname "$0")/../../.." || cd .

python3 aurora930_ros2_pcd_bridge/interactive_capture.py \
    --color-topic /camera/camera/color/image_raw \
    --pc-topic /camera/camera/depth/color/points \
    --output "$OUTPUT_DIR"

echo ""
echo -e "${GREEN}捕捉完成！${NC}"
echo "文件保存在: $OUTPUT_DIR"
ls -lh "$OUTPUT_DIR" | tail -5
