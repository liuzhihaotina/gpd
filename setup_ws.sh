#!/usr/bin/env bash
# =============================================================================
# setup_ws.sh  --  在新机器上一键重建 deptrum_ws ROS2 工作区
#
#   clone 本仓库后，deptrum_ws/ 里只有 src 软链接（build/install/log 不进 git）。
#   本脚本负责：校验软链接 → 检查厂商驱动 → colcon build → 提示 source。
#
# 用法:
#   ./setup_ws.sh              # 建链接并编译
#   ./setup_ws.sh --no-build   # 只建/校验链接，不编译
#
# 前置依赖:
#   - ROS2 humble 已安装并 source (/opt/ros/humble/setup.bash)
#   - 厂商驱动 deptrum-ros-driver 需自行放到 deptrum_ws/src/ 下
#     (私有内网仓库，不随本仓库分发)
# =============================================================================
set -euo pipefail

# 仓库根 = 本脚本所在目录
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$REPO/deptrum_ws"
SRC="$WS/src"

DO_BUILD=1
[[ "${1:-}" == "--no-build" ]] && DO_BUILD=0

echo "[setup_ws] 仓库根: $REPO"

# ---- 1. 建工作区骨架 --------------------------------------------------------
mkdir -p "$SRC"

# ---- 2. 桥接包软链接 (相对路径, 可跨机器) -----------------------------------
LINK="$SRC/aurora930_ros2_pcd_bridge"
if [[ ! -e "$LINK" ]]; then
  echo "[setup_ws] 建软链接 aurora930_ros2_pcd_bridge -> ../../aurora930_ros2_pcd_bridge"
  ln -s ../../aurora930_ros2_pcd_bridge "$LINK"
fi
if [[ ! -d "$LINK/" ]]; then
  echo "[setup_ws] 错误: 桥接包软链接失效, 检查 $REPO/aurora930_ros2_pcd_bridge 是否存在" >&2
  exit 1
fi
echo "[setup_ws] 桥接包 OK"

# ---- 3. 校验厂商驱动 (不随仓库分发) -----------------------------------------
DRIVER="$SRC/deptrum-ros-driver"
if [[ ! -d "$DRIVER" ]]; then
  echo "[setup_ws] 警告: 未找到厂商驱动 $DRIVER" >&2
  echo "           deptrum-ros-driver 是私有内网仓库, 请从内网 GitLab clone 到该路径:" >&2
  echo "             git clone <内网>/prometheus/deptrum-ros-driver.git $DRIVER" >&2
  echo "           然后重新运行本脚本。" >&2
  [[ $DO_BUILD -eq 1 ]] && { echo "[setup_ws] 缺驱动, 跳过编译。" >&2; exit 1; }
else
  echo "[setup_ws] 厂商驱动 OK"
fi

# ---- 4. 编译 ----------------------------------------------------------------
if [[ $DO_BUILD -eq 1 ]]; then
  echo "[setup_ws] colcon build --symlink-install ..."
  cd "$WS"
  colcon build --symlink-install
  echo ""
  echo "[setup_ws] 完成。启用工作区:"
  echo "    source $WS/install/local_setup.bash"
else
  echo "[setup_ws] 已跳过编译 (--no-build)。手动编译: cd $WS && colcon build --symlink-install"
fi
