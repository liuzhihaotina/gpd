#!/usr/bin/env bash
# =============================================================================
# setup_ws.sh  --  在新机器上一键重建 deptrum_ws ROS2 工作区
#
#   clone 本仓库后，deptrum_ws/ 里只有 src 软链接（build/install/log 不进 git）。
#   本脚本负责：校验软链接 → 检查厂商驱动 → colcon build → 提示 source。
#
# 用法:
#   ./setup_ws.sh                    # 建链接并编译 (自动探测厂商驱动)
#   ./setup_ws.sh --no-build         # 只建/校验链接，不编译
#   ./setup_ws.sh --driver <路径>    # 手动指定厂商驱动目录 (含 package.xml 那层)
#   DEPTRUM_DRIVER=<路径> ./setup_ws.sh   # 用环境变量指定，等价于 --driver
#
# 前置依赖:
#   - ROS2 humble 已安装 (source /opt/ros/humble/setup.bash 或 setup.zsh)
#     未 source 时脚本会自动尝试 source /opt/ros/*/setup.bash
#   - 厂商驱动 (deptrum-ros-driver*) 私有内网仓库，不随本仓库分发。
#     脚本会在 src/ 下建软链接指向它，无需搬动驱动本体。
# =============================================================================
set -euo pipefail

# 仓库根 = 本脚本所在目录
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$REPO/deptrum_ws"
SRC="$WS/src"

DO_BUILD=1
DRIVER_ARG="${DEPTRUM_DRIVER:-}"
while [[ $# -gt 0 ]]; do
  case "$1" in
    --no-build) DO_BUILD=0; shift ;;
    --driver)   DRIVER_ARG="$2"; shift 2 ;;
    *) echo "[setup_ws] 未知参数: $1" >&2; exit 2 ;;
  esac
done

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

# ---- 3. 厂商驱动 (建软链接指向驱动，无需搬动) --------------------------------
DRIVER_LINK="$SRC/deptrum-ros-driver"

# 已经是真实目录或有效软链接 → 直接用
if [[ -d "$DRIVER_LINK/" ]]; then
  echo "[setup_ws] 厂商驱动 OK (已存在: $(readlink -f "$DRIVER_LINK"))"

# 用户通过参数/环境变量指定了路径
elif [[ -n "$DRIVER_ARG" ]]; then
  if [[ ! -d "$DRIVER_ARG" ]]; then
    echo "[setup_ws] 错误: --driver 指定路径不存在: $DRIVER_ARG" >&2; exit 1
  fi
  echo "[setup_ws] 建驱动软链接 deptrum-ros-driver -> $DRIVER_ARG"
  ln -s "$(realpath "$DRIVER_ARG")" "$DRIVER_LINK"
  echo "[setup_ws] 厂商驱动 OK"

# 自动探测常见位置（适配不同机器目录结构）
else
  FOUND=""
  SEARCH_HINTS=(
    # 机械臂上已知路径
    "$REPO/../third_party_ros2/third_party_ws/src/deptrum-ros-driver"*
    "$HOME/third_party_ros2/third_party_ws/src/deptrum-ros-driver"*
    "/opt/deptrum/deptrum-ros-driver"*
  )
  for hint in "${SEARCH_HINTS[@]}"; do
    # glob 展开后取第一个有 package.xml 的
    for candidate in $hint; do
      if [[ -f "$candidate/package.xml" ]]; then
        FOUND="$candidate"; break 2
      fi
    done
  done

  if [[ -n "$FOUND" ]]; then
    echo "[setup_ws] 自动探测到驱动: $FOUND"
    echo "[setup_ws] 建驱动软链接 deptrum-ros-driver -> $FOUND"
    ln -s "$(realpath "$FOUND")" "$DRIVER_LINK"
    echo "[setup_ws] 厂商驱动 OK"
  else
    echo "[setup_ws] 警告: 未找到厂商驱动，可用以下方式指定:" >&2
    echo "             ./setup_ws.sh --driver <驱动目录路径>" >&2
    echo "             DEPTRUM_DRIVER=<路径> ./setup_ws.sh" >&2
    echo "           例如:" >&2
    echo "             ./setup_ws.sh --driver ~/third_party_ros2/third_party_ws/src/deptrum-ros-driver-aurora930-0.2.1001" >&2
    [[ $DO_BUILD -eq 1 ]] && { echo "[setup_ws] 缺驱动，跳过编译。" >&2; exit 1; }
  fi
fi

# ---- 4. 编译 ----------------------------------------------------------------
if [[ $DO_BUILD -eq 1 ]]; then
  # 4.0 确保 ROS2 环境已 source，否则 colcon/ament_cmake 找不到会抛难懂的 CMake 错
  if [[ -z "${AMENT_PREFIX_PATH:-}" ]] || ! command -v colcon >/dev/null 2>&1; then
    echo "[setup_ws] 未检测到 ROS2 环境，尝试自动 source ..." >&2
    SOURCED=""
    # 本脚本是 bash，source .bash 版即可（交互 shell 是 zsh 也不影响）
    # ROS2 的 setup 脚本引用未定义变量，与 set -u 冲突，source 时临时关掉 -u
    set +u
    for ros_setup in /opt/ros/humble/setup.bash /opt/ros/*/setup.bash; do
      if [[ -f "$ros_setup" ]]; then
        # shellcheck disable=SC1090
        source "$ros_setup" && SOURCED="$ros_setup" && break
      fi
    done
    set -u
    if [[ -z "$SOURCED" ]] || ! command -v colcon >/dev/null 2>&1; then
      echo "[setup_ws] 错误: 未找到可用的 ROS2 环境，请先手动 source 再重跑：" >&2
      echo "    source /opt/ros/humble/setup.bash    # bash" >&2
      echo "    source /opt/ros/humble/setup.zsh     # zsh" >&2
      exit 1
    fi
    echo "[setup_ws] 已自动 source: $SOURCED"
  fi

  echo "[setup_ws] colcon build --symlink-install ..."
  cd "$WS"
  colcon build --symlink-install
  echo ""
  echo "[setup_ws] 完成。启用工作区 (按你的 shell 选一种):"
  echo "    source $WS/install/local_setup.bash    # bash"
  echo "    source $WS/install/local_setup.zsh     # zsh"
else
  echo "[setup_ws] 已跳过编译 (--no-build)。手动编译: cd $WS && colcon build --symlink-install"
fi
