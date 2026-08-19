#!/bin/bash
# 交互式捕捉工具 - 快速测试脚本
# 验证所有依赖和功能是否正常

set -e

echo "=== 交互式捕捉工具 - 环境检查 ==="
echo ""

# 1. Python依赖检查
echo "► 检查Python依赖..."
python3 << 'EOF'
import sys

required = {
    'rclpy': 'ROS2 Python客户端',
    'cv_bridge': 'ROS2-OpenCV桥接',
    'message_filters': 'ROS2消息同步',
    'numpy': 'NumPy数组库',
    'yaml': 'YAML解析',
    'cv2': 'OpenCV',
}

optional = {
    'pandas': '数据分析（analyze_captures.py）',
    'matplotlib': '可视化（analyze_captures.py --visualize）',
}

missing_required = []
missing_optional = []

for module, desc in required.items():
    try:
        __import__(module)
        print(f"  ✓ {module:20s} - {desc}")
    except ImportError:
        print(f"  ✗ {module:20s} - {desc}")
        missing_required.append(module)

print("")
for module, desc in optional.items():
    try:
        __import__(module)
        print(f"  ✓ {module:20s} - {desc}")
    except ImportError:
        print(f"  ○ {module:20s} - {desc} (可选)")
        missing_optional.append(module)

if missing_required:
    print(f"\n错误: 缺少必需依赖: {', '.join(missing_required)}")
    sys.exit(1)

print("\n✓ 所有必需依赖已安装")
EOF

echo ""

# 2. ROS2环境检查
echo "► 检查ROS2环境..."
if command -v ros2 &> /dev/null; then
    echo "  ✓ ros2 命令可用"
else
    echo "  ✗ ros2 命令未找到"
    echo "    请执行: source /opt/ros/humble/setup.bash"
    exit 1
fi

# 3. 文件完整性检查
echo ""
echo "► 检查文件完整性..."

FILES=(
    "aurora930_ros2_pcd_bridge/interactive_capture.py"
    "aurora930_ros2_pcd_bridge/interactive_capture_v2.py"
    "aurora930_ros2_pcd_bridge/analyze_captures.py"
    "docs/D435i/scripts/capture_with_target.sh"
    "docs/D435i/scripts/capture_v2.sh"
    "docs/D435i/交互式捕捉使用指南.md"
    "docs/D435i/交互式捕捉V2完整指南.md"
)

MISSING=0
for file in "${FILES[@]}"; do
    if [ -f "$file" ]; then
        echo "  ✓ $file"
    else
        echo "  ✗ $file (缺失)"
        MISSING=1
    fi
done

if [ $MISSING -eq 1 ]; then
    echo ""
    echo "错误: 部分文件缺失"
    exit 1
fi

echo ""
echo "► 检查可执行权限..."
for file in "${FILES[@]}"; do
    if [[ "$file" == *.py ]] || [[ "$file" == *.sh ]]; then
        if [ -x "$file" ]; then
            echo "  ✓ $file"
        else
            echo "  ○ $file (添加执行权限中...)"
            chmod +x "$file"
        fi
    fi
done

# 4. 相机话题检查
echo ""
echo "► 检查相机话题（需要相机运行）..."

TOPICS=(
    "/camera/camera/color/image_raw"
    "/camera/camera/aligned_depth_to_color/image_raw"
    "/camera/camera/depth/color/points"
    "/camera/camera/color/camera_info"
)

CAMERA_RUNNING=0
for topic in "${TOPICS[@]}"; do
    if ros2 topic list 2>/dev/null | grep -q "^${topic}$"; then
        echo "  ✓ $topic"
        CAMERA_RUNNING=1
    else
        echo "  ○ $topic (相机未运行)"
    fi
done

if [ $CAMERA_RUNNING -eq 0 ]; then
    echo ""
    echo "提示: 相机未运行，请先启动："
    echo "  bash docs/D435i/scripts/start_d435i.sh"
else
    echo ""
    echo "✓ 相机运行正常"
fi

# 5. 语法检查
echo ""
echo "► Python语法检查..."
python3 -m py_compile aurora930_ros2_pcd_bridge/interactive_capture.py
python3 -m py_compile aurora930_ros2_pcd_bridge/interactive_capture_v2.py
python3 -m py_compile aurora930_ros2_pcd_bridge/analyze_captures.py
echo "  ✓ 所有Python脚本语法正确"

# 6. 创建测试目录
echo ""
echo "► 创建测试目录..."
TEST_DIR="./test_captures"
mkdir -p "$TEST_DIR"
echo "  ✓ 测试目录: $TEST_DIR"

echo ""
echo "═══════════════════════════════════════════════════════"
echo "✓ 环境检查完成！"
echo "═══════════════════════════════════════════════════════"
echo ""
echo "快速启动命令："
echo ""
echo "  V1 (单目标简化版):"
echo "    bash docs/D435i/scripts/capture_with_target.sh"
echo ""
echo "  V2 (多目标增强版，推荐):"
echo "    bash docs/D435i/scripts/capture_v2.sh"
echo ""
echo "  数据分析:"
echo "    python3 aurora930_ros2_pcd_bridge/analyze_captures.py ./captured_data --report"
echo ""
echo "详细文档: docs/D435i/交互式捕捉V2完整指南.md"
