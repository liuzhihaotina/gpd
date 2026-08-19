#!/bin/bash
# 一键演示 - 交互式捕捉工具完整演示流程
# 用于快速展示所有功能

set -e

GREEN='\033[0;32m'
BLUE='\033[0;34m'
YELLOW='\033[1;33m'
NC='\033[0m'

clear

echo -e "${GREEN}"
cat << 'EOF'
╔══════════════════════════════════════════════════════════════╗
║                                                              ║
║     D435i 交互式捕捉工具 - 完整功能演示                     ║
║                                                              ║
║     此脚本将引导你体验所有核心功能                          ║
║                                                              ║
╚══════════════════════════════════════════════════════════════╝
EOF
echo -e "${NC}"

echo ""
echo -e "${BLUE}演示内容：${NC}"
echo "  1. 环境检查"
echo "  2. V1工具演示（单目标）"
echo "  3. V2工具演示（多目标+深度可视化）"
echo "  4. 数据分析演示"
echo "  5. 可视化报告生成"
echo ""

read -p "按Enter开始演示，或Ctrl+C退出... " -s
echo ""

# ========== 第1步：环境检查 ==========
echo -e "${GREEN}═══════════════════════════════════════════════════${NC}"
echo -e "${GREEN}第1步: 环境检查${NC}"
echo -e "${GREEN}═══════════════════════════════════════════════════${NC}"
echo ""

bash docs/D435i/scripts/test_capture_tools.sh || {
    echo ""
    echo -e "${YELLOW}环境检查发现问题，请先解决后再继续${NC}"
    exit 1
}

echo ""
read -p "环境检查完成，按Enter继续... " -s
echo ""

# ========== 第2步：V1演示 ==========
echo -e "${GREEN}═══════════════════════════════════════════════════${NC}"
echo -e "${GREEN}第2步: V1工具演示（单目标简化版）${NC}"
echo -e "${GREEN}═══════════════════════════════════════════════════${NC}"
echo ""

echo -e "${BLUE}V1特点：${NC}"
echo "  • 单目标标记"
echo "  • 基础RGB+点云捕捉"
echo "  • 适合快速验证"
echo ""

DEMO_DIR="./demo_captures_v1"
mkdir -p "$DEMO_DIR"

echo -e "${YELLOW}即将启动V1工具...${NC}"
echo ""
echo "演示操作："
echo "  1. 等待窗口显示图像"
echo "  2. 用鼠标左键点击一个物体中心"
echo "  3. 按空格键保存"
echo "  4. 按Q键退出"
echo ""
read -p "按Enter启动V1工具... " -s
echo ""

timeout 60 bash docs/D435i/scripts/capture_with_target.sh "$DEMO_DIR" || true

echo ""
echo -e "${GREEN}✓ V1演示完成${NC}"
echo ""

if [ -f "$DEMO_DIR"/*.json ]; then
    echo "查看V1保存的文件："
    ls -lh "$DEMO_DIR" | tail -5
    echo ""
    echo "查看元数据："
    cat "$DEMO_DIR"/*.json | head -30
fi

echo ""
read -p "按Enter继续到V2演示... " -s
echo ""

# ========== 第3步：V2演示 ==========
echo -e "${GREEN}═══════════════════════════════════════════════════${NC}"
echo -e "${GREEN}第3步: V2工具演示（多目标增强版）${NC}"
echo -e "${GREEN}═══════════════════════════════════════════════════${NC}"
echo ""

echo -e "${BLUE}V2新特性：${NC}"
echo "  • 多目标标记（无限制）"
echo "  • 时间同步（message_filters）"
echo "  • 深度可视化（热力图）"
echo "  • 自动坐标转换（相机系→基座系）"
echo "  • 深度质量评估"
echo "  • ROI点云提取"
echo ""

DEMO_DIR_V2="./demo_captures_v2"
mkdir -p "$DEMO_DIR_V2"

echo -e "${YELLOW}即将启动V2工具...${NC}"
echo ""
echo "演示操作："
echo "  1. 用鼠标左键点击多个物体（尝试3-5个）"
echo "  2. 按D键切换深度图显示"
echo "  3. 按S键查看统计信息"
echo "  4. 按空格键保存所有目标"
echo "  5. 按C键清除标记（可选）"
echo "  6. 按+/-键调整ROI大小（可选）"
echo "  7. 按Q键退出"
echo ""
read -p "按Enter启动V2工具... " -s
echo ""

# 检查是否有手眼标定文件
CAMERA_INFO=""
if [ -f ~/ros2_ws/src/peripherals/config/camera_info.yaml ]; then
    CAMERA_INFO="~/ros2_ws/src/peripherals/config/camera_info.yaml"
    echo -e "${GREEN}✓ 检测到手眼标定文件，将显示基座坐标${NC}"
fi

timeout 120 bash docs/D435i/scripts/capture_v2.sh "$DEMO_DIR_V2" "$CAMERA_INFO" || true

echo ""
echo -e "${GREEN}✓ V2演示完成${NC}"
echo ""

if [ -f "$DEMO_DIR_V2"/*.json ]; then
    echo "查看V2保存的文件："
    ls -lh "$DEMO_DIR_V2" | tail -10
    echo ""
    
    # 显示目标数量
    TARGET_COUNT=$(grep -c '"id":' "$DEMO_DIR_V2"/*.json | head -1 | cut -d: -f2)
    echo -e "${GREEN}本次标记了 $TARGET_COUNT 个目标${NC}"
fi

echo ""
read -p "按Enter继续到数据分析... " -s
echo ""

# ========== 第4步：数据分析 ==========
echo -e "${GREEN}═══════════════════════════════════════════════════${NC}"
echo -e "${GREEN}第4步: 数据分析${NC}"
echo -e "${GREEN}═══════════════════════════════════════════════════${NC}"
echo ""

if [ -d "$DEMO_DIR_V2" ] && [ -f "$DEMO_DIR_V2"/*.json ]; then
    echo -e "${BLUE}运行 analyze_captures.py...${NC}"
    echo ""
    
    python3 aurora930_ros2_pcd_bridge/analyze_captures.py "$DEMO_DIR_V2" --report
    
    echo ""
    echo -e "${BLUE}导出CSV...${NC}"
    python3 aurora930_ros2_pcd_bridge/analyze_captures.py "$DEMO_DIR_V2" --export "$DEMO_DIR_V2/demo_targets.csv"
    
    if [ -f "$DEMO_DIR_V2/demo_targets.csv" ]; then
        echo ""
        echo "CSV内容预览："
        head -5 "$DEMO_DIR_V2/demo_targets.csv"
    fi
else
    echo -e "${YELLOW}⚠ 没有V2数据，跳过分析${NC}"
fi

echo ""
read -p "按Enter继续到可视化... " -s
echo ""

# ========== 第5步：可视化 ==========
echo -e "${GREEN}═══════════════════════════════════════════════════${NC}"
echo -e "${GREEN}第5步: 可视化报告${NC}"
echo -e "${GREEN}═══════════════════════════════════════════════════${NC}"
echo ""

# 检查matplotlib
if python3 -c "import matplotlib" 2>/dev/null; then
    echo -e "${BLUE}生成3D可视化...${NC}"
    echo ""
    
    python3 aurora930_ros2_pcd_bridge/analyze_captures.py "$DEMO_DIR_V2" --visualize
    
    if [ -f "$DEMO_DIR_V2/visualization_3d.png" ]; then
        echo ""
        echo -e "${GREEN}✓ 可视化已保存:${NC}"
        echo "  • $DEMO_DIR_V2/visualization_3d.png"
        echo "  • $DEMO_DIR_V2/visualization_quality.png"
        echo ""
        echo "使用图片查看器打开这些文件"
    fi
else
    echo -e "${YELLOW}⚠ matplotlib未安装，跳过可视化${NC}"
    echo "安装方法: pip3 install matplotlib"
fi

echo ""
echo -e "${GREEN}═══════════════════════════════════════════════════${NC}"
echo -e "${GREEN}演示完成！${NC}"
echo -e "${GREEN}═══════════════════════════════════════════════════${NC}"
echo ""

echo -e "${BLUE}生成的演示文件：${NC}"
echo ""
echo "V1演示目录: $DEMO_DIR"
if [ -d "$DEMO_DIR" ]; then
    ls -lh "$DEMO_DIR" | tail -5
fi
echo ""

echo "V2演示目录: $DEMO_DIR_V2"
if [ -d "$DEMO_DIR_V2" ]; then
    ls -lh "$DEMO_DIR_V2" | tail -10
fi
echo ""

echo -e "${YELLOW}后续学习建议：${NC}"
echo ""
echo "1. 阅读完整文档："
echo "   docs/D435i/交互式捕捉V2完整指南.md"
echo ""
echo "2. 查看快速参考："
echo "   docs/D435i/快速参考.md"
echo ""
echo "3. 实践典型场景："
echo "   • 抓取目标确认"
echo "   • 手眼标定验证"
echo "   • 数据集采集"
echo "   • 工作空间映射"
echo ""
echo "4. 集成到项目："
echo "   • 修改 auto_grasp.py 添加 --manual 参数"
echo "   • 使用 analyze_captures.py 批量处理数据"
echo ""

echo -e "${GREEN}感谢使用！${NC}"
