#!/usr/bin/env bash
# 公共函数：路径、日志、ROS 环境

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export REPO_ROOT="$ROOT"

mkdir -p "$ROOT/log"
TS="$(date +%Y%m%d_%H%M%S)"

# 用法：init_log 02_build
init_log() {
  LOG_FILE="$ROOT/log/${TS}_$1.log"
  # 同时输出到终端和日志文件
  exec > >(tee -a "$LOG_FILE") 2>&1
  echo "== [$(date '+%F %T')] $1 =="
  echo "== log: $LOG_FILE"
}

# 载入 ROS 2 与本工作区 overlay
source_env() {
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
  if [ -f "$ROOT/install/setup.bash" ]; then
    # shellcheck disable=SC1091
    source "$ROOT/install/setup.bash"
  fi
  set -u
}
