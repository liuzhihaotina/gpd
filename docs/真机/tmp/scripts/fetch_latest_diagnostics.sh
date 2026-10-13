#!/usr/bin/env bash
# 默认只在机械臂 diagnostic_pcd 目录中查找最新完整数据。
# 默认不启动 ROS，不修改机械臂文件，不执行机械臂动作。
#
# 用法：
#   ./fetch_latest_diagnostics.sh
#   SSH_PASSWORD=raspberrypi ./fetch_latest_diagnostics.sh
#   ./fetch_latest_diagnostics.sh --source /home/ubuntu/gpd/diagnostic_pcd

set -euo pipefail

ROBOT_HOST="${ROBOT_HOST:-192.168.43.185}"
ROBOT_USER="${ROBOT_USER:-pi}"
ROBOT_CONTAINER="${ROBOT_CONTAINER:-ArmPiUltra}"
LOCAL_DATA="${LOCAL_DATA:-/ws/docs/真机/tmp/data}"
LOCAL_CHECK="${LOCAL_CHECK:-/ws/docs/真机/tmp/check_imgs}"
REMOTE_ROOTS=(
  "${REMOTE_ROOT:-/home/ubuntu/gpd/diagnostic_pcd}"
)
REMOTE_SOURCE=""

usage() {
  cat <<'EOF'
从机械臂容器 diagnostic_pcd 目录抓取最新 PCD/PNG，并生成 raw/filtered/RGB 对照图。

选项：
  --source DIR   只在指定机械臂目录递归查找；默认 /home/ubuntu/gpd/diagnostic_pcd
  --help         显示帮助

环境变量：
  ROBOT_HOST       默认 192.168.43.185
  ROBOT_USER       默认 pi
  ROBOT_CONTAINER  默认 ArmPiUltra
  SSH_PASSWORD     可选；不设置时使用 SSH 密钥或交互密码
  LOCAL_DATA       默认 /ws/docs/真机/tmp/data
  LOCAL_CHECK      默认 /ws/docs/真机/tmp/check_imgs
EOF
}

while (($#)); do
  case "$1" in
    --source)
      (($# >= 2)) || { echo "--source 缺少目录" >&2; exit 2; }
      REMOTE_SOURCE="$2"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "未知参数：$1" >&2
      exit 2
      ;;
  esac
done

if [[ -n "$REMOTE_SOURCE" ]]; then
  REMOTE_ROOTS=("$REMOTE_SOURCE")
fi

SSH_OPTS=(-T -o ConnectTimeout=10 -o StrictHostKeyChecking=accept-new)
SSH_PASSWORD="${SSH_PASSWORD:-}"

ssh_run() {
  if [[ -n "$SSH_PASSWORD" && -x "$(command -v sshpass 2>/dev/null || true)" ]]; then
    SSHPASS="$SSH_PASSWORD" sshpass -e ssh "${SSH_OPTS[@]}" "$@"
  else
    ssh "${SSH_OPTS[@]}" "$@"
  fi
}

if ! ssh_run -o BatchMode=yes "$ROBOT_USER@$ROBOT_HOST" true >/dev/null 2>&1; then
  if [[ -z "$SSH_PASSWORD" ]]; then
    read -r -s -p "SSH 密码 ${ROBOT_USER}@${ROBOT_HOST}: " SSH_PASSWORD
    echo
  fi
fi

REMOTE_ROOT_ARGS=""
for root in "${REMOTE_ROOTS[@]}"; do
  REMOTE_ROOT_ARGS+=" $(printf '%q' "$root")"
done

REMOTE_FIND=$(cat <<EOF
set -e
for root in$REMOTE_ROOT_ARGS; do
  [[ -d "\$root" ]] || continue
  find "\$root" -type f -name '*.pcd' ! -name '*_raw.pcd' \\
    -printf '%T@\\t%p\\n' 2>/dev/null
done | sort -nr | while IFS=	 read -r mtime pcd; do
  base="\${pcd%.pcd}"
  [[ -f "\$base.png" ]] || continue
  printf '%s\\n' "\$pcd"
  break
done
EOF
)
# The shell fragment above is intentionally sent to zsh in container.
LATEST=$(ssh_run "$ROBOT_USER@$ROBOT_HOST" \
  "docker exec -i -u ubuntu -w /home/ubuntu/gpd $ROBOT_CONTAINER /bin/zsh -lc $(printf '%q' "$REMOTE_FIND")")
LATEST="${LATEST##*$'\n'}"
[[ -n "$LATEST" ]] || { echo "未找到带同名 PNG 的 PCD" >&2; exit 1; }

REMOTE_BASE="${LATEST%.pcd}"
REMOTE_RAW="${REMOTE_BASE}_raw.pcd"
REMOTE_PNG="${REMOTE_BASE}.png"
STEM="${LATEST##*/}"
STEM="${STEM%.pcd}"
LOCAL_PCD="$LOCAL_DATA/$STEM.pcd"
LOCAL_PNG="$LOCAL_DATA/$STEM.png"
LOCAL_RAW="$LOCAL_DATA/${STEM}_raw.pcd"
OUTPUT="$LOCAL_CHECK/${STEM}_raw_filtered_compare.png"

mkdir -p "$LOCAL_DATA" "$LOCAL_CHECK"

echo "机械臂最新 PCD：$LATEST"
echo "本机数据目录：$LOCAL_DATA"

fetch_file() {
  local remote="$1"
  local local_path="$2"
  ssh_run "$ROBOT_USER@$ROBOT_HOST" \
    "docker exec -i -u ubuntu $ROBOT_CONTAINER /bin/zsh -lc $(printf '%q' "cat $(printf '%q' "$remote")")" \
    > "$local_path"
  [[ -s "$local_path" ]] || { echo "下载失败或文件为空：$remote" >&2; exit 1; }
}

fetch_file "$REMOTE_BASE.pcd" "$LOCAL_PCD"
fetch_file "$REMOTE_PNG" "$LOCAL_PNG"

HAS_RAW=0
if ssh_run "$ROBOT_USER@$ROBOT_HOST" \
  "docker exec -i -u ubuntu $ROBOT_CONTAINER /bin/zsh -lc $(printf '%q' "test -f $(printf '%q' "$REMOTE_RAW")")" \
  >/dev/null 2>&1; then
  fetch_file "$REMOTE_RAW" "$LOCAL_RAW"
  HAS_RAW=1
fi

if (( HAS_RAW == 1 )); then
  RAW_ARG=(--raw "$LOCAL_RAW")
  echo "raw PCD：$LOCAL_RAW"
else
  RAW_ARG=()
  echo "警告：远端没有同名 raw PCD；生成 filtered-only 检查图。" >&2
fi

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
python3 "$SCRIPT_DIR/visualize_raw_filtered.py" \
  --rgb "$LOCAL_PNG" \
  "${RAW_ARG[@]}" \
  --filtered "$LOCAL_PCD" \
  --output "$OUTPUT"

if (( HAS_RAW == 0 )); then
  echo "警告：$OUTPUT 是 filtered-only 图，不代表过滤前后差异。" >&2
fi

echo "完成："
echo "  PCD：$LOCAL_PCD"
echo "  PNG：$LOCAL_PNG"
echo "  检查图：$OUTPUT"
