#!/bin/bash
# D435i 交互式捕捉工具 V2 - 启动脚本
# 增强功能：多目标、深度可视化、坐标转换、ROI提取

set -e

GREEN='\033[0;32m'
YELLOW='\033[1;33m'
RED='\033[0;31m'
BLUE='\033[0;34m'
NC='\033[0m'

echo -e "${GREEN}╔════════════════════════════════════════════════════╗${NC}"
echo -e "${GREEN}║   D435i 交互式捕捉工具 V2 (增强版)              ║${NC}"
echo -e "${GREEN}╚════════════════════════════════════════════════════╝${NC}"
echo ""

# 检查ROS2环境
if ! command -v ros2 &> /dev/null; then
    echo -e "${RED}✗ 错误: 找不到 ros2 命令${NC}"
    echo "请先执行: source /opt/ros/humble/setup.bash"
    exit 1
fi

# 检查相机节点
echo -e "${BLUE}► 检查相机节点...${NC}"
if ros2 node list 2>/dev/null | grep -q "camera"; then
    echo -e "${GREEN}✓ 相机节点运行中${NC}"
else
    echo -e "${YELLOW}⚠ 警告: 未检测到相机节点${NC}"
    echo "请先启动D435i相机："
    echo "  bash docs/D435i/scripts/start_d435i.sh"
    echo ""
    read -p "按Enter继续，或Ctrl+C退出: "
fi

# 检查话题
echo -e "${BLUE}► 检查话题发布...${NC}"
REQUIRED_TOPICS=(
    "/camera/camera/color/image_raw"
    "/camera/camera/aligned_depth_to_color/image_raw"
    "/camera/camera/depth/color/points"
)

MISSING_TOPICS=()
for topic in "${REQUIRED_TOPICS[@]}"; do
    if ros2 topic list 2>/dev/null | grep -q "^${topic}$"; then
        echo -e "  ${GREEN}✓${NC} $topic"
    else
        echo -e "  ${RED}✗${NC} $topic"
        MISSING_TOPICS+=("$topic")
    fi
done

if [ ${#MISSING_TOPICS[@]} -gt 0 ]; then
    echo -e "${YELLOW}⚠ 警告: 缺少 ${#MISSING_TOPICS[@]} 个话题${NC}"
    echo "确保相机启动参数包含:"
    echo "  align_depth.enable:=true"
    echo "  pointcloud.enable:=true"
    echo ""
    read -p "按Enter继续，或Ctrl+C退出: "
fi

# 解析参数
OUTPUT_DIR="${1:-./captured_data}"
CAMERA_INFO_FILE="${2:-}"
SHOW_DEPTH="${3:-false}"

mkdir -p "$OUTPUT_DIR"

# 构建命令参数
CMD_ARGS="--output $OUTPUT_DIR"

if [ -n "$CAMERA_INFO_FILE" ] && [ -f "$CAMERA_INFO_FILE" ]; then
    CMD_ARGS="$CMD_ARGS --camera-info $CAMERA_INFO_FILE"
    echo -e "${GREEN}✓ 手眼标定文件: $CAMERA_INFO_FILE${NC}"
fi

if [ "$SHOW_DEPTH" = "true" ]; then
    CMD_ARGS="$CMD_ARGS --show-depth"
fi

echo ""
echo -e "${GREEN}═══════════════════════════════════════════════════${NC}"
echo -e "${BLUE}输出目录:${NC} $OUTPUT_DIR"
echo -e "${BLUE}ROI大小:${NC} 30px (可用+/-键调整)"
echo -e "${GREEN}═══════════════════════════════════════════════════${NC}"
echo ""

echo -e "${YELLOW}╔═══════════════════════════════════════════════════╗${NC}"
echo -e "${YELLOW}║                  操作说明                         ║${NC}"
echo -e "${YELLOW}╠═══════════════════════════════════════════════════╣${NC}"
echo -e "${YELLOW}║  ${GREEN}鼠标左键${YELLOW}    │ 添加目标点（支持多个）          ║${NC}"
echo -e "${YELLOW}║  ${GREEN}鼠标右键${YELLOW}    │ 删除最近的点                    ║${NC}"
echo -e "${YELLOW}║  ${GREEN}空格键${YELLOW}      │ 保存所有目标（RGB+深度+点云）   ║${NC}"
echo -e "${YELLOW}║  ${GREEN}D键${YELLOW}         │ 切换深度热力图显示              ║${NC}"
echo -e "${YELLOW}║  ${GREEN}C键${YELLOW}         │ 清除所有标记                    ║${NC}"
echo -e "${YELLOW}║  ${GREEN}S键${YELLOW}         │ 显示统计信息                    ║${NC}"
echo -e "${YELLOW}║  ${GREEN}+/- 键${YELLOW}      │ 调整ROI大小                     ║${NC}"
echo -e "${YELLOW}║  ${GREEN}H键${YELLOW}         │ 显示帮助                        ║${NC}"
echo -e "${YELLOW}║  ${GREEN}Q键${YELLOW}         │ 退出                            ║${NC}"
echo -e "${YELLOW}╚═══════════════════════════════════════════════════╝${NC}"
echo ""

echo -e "${GREEN}新特性:${NC}"
echo "  • 时间同步：RGB和深度精确对齐"
echo "  • 多目标：一次标记多个物体"
echo "  • 深度统计：显示ROI区域深度质量"
echo "  • 坐标转换：自动转换到机械臂基座坐标系"
echo "  • ROI点云：自动提取每个目标周围点云"
echo ""

read -p "按任意键启动... " -n 1 -s
echo ""
echo ""

# 切换到项目根目录
cd ~/gpd 2>/dev/null || cd "$(dirname "$0")/../../.." || cd .

# 启动V2版本
echo -e "${GREEN}► 启动捕捉工具...${NC}"
python3 aurora930_ros2_pcd_bridge/interactive_capture_v2.py $CMD_ARGS

echo ""
echo -e "${GREEN}═══════════════════════════════════════════════════${NC}"
echo -e "${GREEN}捕捉完成！${NC}"
echo -e "${BLUE}文件保存在:${NC} $OUTPUT_DIR"
echo ""

# 显示最新文件
if [ -d "$OUTPUT_DIR" ]; then
    echo -e "${BLUE}最近保存的文件:${NC}"
    ls -lht "$OUTPUT_DIR"/*.json 2>/dev/null | head -3 | while read line; do
        echo "  $line"
    done
    
    # 统计
    TOTAL_CAPTURES=$(ls -1 "$OUTPUT_DIR"/*.json 2>/dev/null | wc -l)
    TOTAL_SIZE=$(du -sh "$OUTPUT_DIR" 2>/dev/null | cut -f1)
    echo ""
    echo -e "${GREEN}统计:${NC} $TOTAL_CAPTURES 次捕捉, 总大小: $TOTAL_SIZE"
fi
