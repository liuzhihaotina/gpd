#!/bin/bash
# D435i交互式捕捉 - 无GUI启动脚本（Docker/SSH环境）

set -e

GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m'

echo -e "${GREEN}╔════════════════════════════════════════════════════╗${NC}"
echo -e "${GREEN}║   D435i 交互式捕捉工具 (无GUI模式)              ║${NC}"
echo -e "${GREEN}╚════════════════════════════════════════════════════╝${NC}"
echo ""

# 检查相机
echo -e "${BLUE}► 检查相机节点...${NC}"
if ros2 node list 2>/dev/null | grep -q "camera"; then
    echo -e "${GREEN}✓ 相机节点运行中${NC}"
else
    echo -e "${YELLOW}⚠ 警告: 未检测到相机节点${NC}"
    echo "请先启动: bash docs/D435i/scripts/start_d435i.sh"
    read -p "按Enter继续，或Ctrl+C退出: "
fi

# 参数
OUTPUT_DIR="${1:-./captured_data}"
CAMERA_INFO="${2:-}"
MODE="${3:-interactive}"

mkdir -p "$OUTPUT_DIR"

echo ""
echo -e "${GREEN}═══════════════════════════════════════════════════${NC}"
echo -e "${BLUE}输出目录:${NC} $OUTPUT_DIR"
echo -e "${BLUE}运行模式:${NC} $MODE"
echo -e "${GREEN}═══════════════════════════════════════════════════${NC}"
echo ""

CMD_ARGS="--output $OUTPUT_DIR"

if [ -n "$CAMERA_INFO" ] && [ -f "$CAMERA_INFO" ]; then
    CMD_ARGS="$CMD_ARGS --camera-info $CAMERA_INFO"
    echo -e "${GREEN}✓ 手眼标定: $CAMERA_INFO${NC}"
fi

echo -e "${YELLOW}╔═══════════════════════════════════════════════════╗${NC}"
echo -e "${YELLOW}║              使用说明（命令行模式）               ║${NC}"
echo -e "${YELLOW}╠═══════════════════════════════════════════════════╣${NC}"
echo -e "${YELLOW}║  add <x> <y>  │ 添加目标点（像素坐标）          ║${NC}"
echo -e "${YELLOW}║  list         │ 列出所有目标                    ║${NC}"
echo -e "${YELLOW}║  clear        │ 清除所有标记                    ║${NC}"
echo -e "${YELLOW}║  save         │ 保存当前帧                      ║${NC}"
echo -e "${YELLOW}║  info         │ 显示图像信息                    ║${NC}"
echo -e "${YELLOW}║  quit         │ 退出                            ║${NC}"
echo -e "${YELLOW}╚═══════════════════════════════════════════════════╝${NC}"
echo ""

echo -e "${BLUE}示例:${NC}"
echo "  add 640 360     # 添加图像中心点"
echo "  add 800 300     # 添加另一个点"
echo "  list            # 查看已添加的点"
echo "  save            # 保存"
echo "  quit            # 退出"
echo ""

cd ~/gpd 2>/dev/null || cd "$(dirname "$0")/../../.." || cd .

python3 aurora930_ros2_pcd_bridge/interactive_capture_headless.py $CMD_ARGS

echo ""
echo -e "${GREEN}═══════════════════════════════════════════════════${NC}"
echo -e "${GREEN}捕捉完成！${NC}"
echo -e "${BLUE}文件保存在:${NC} $OUTPUT_DIR"

if [ -d "$OUTPUT_DIR" ]; then
    ls -lht "$OUTPUT_DIR"/*.json 2>/dev/null | head -3
fi
