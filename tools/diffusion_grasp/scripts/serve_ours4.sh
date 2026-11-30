#!/usr/bin/env bash
# Switch the cloud policy server to a checkpoint and re-open the tunnel.
#   ./scripts/serve_ours4.sh                        # ours4/14999
#   ./scripts/serve_ours4.sh ours3                  # ours3/9999
#   ./scripts/serve_ours4.sh ours7/14999 train_ours_ft   # B' checkpoint needs its own config
#   （组目录自动跟着 config 走：train_ours_ft/ours7/14999）
set -uo pipefail
TAG="${1:-ours4/14999}"          # <exp>/<step>, e.g. ours4/14999 or ours3/9999
CONFIG="${2:-train_ours}"        # config used at train time; ours7 (B') is train_ours_ft
# 服务器地址只有一个来源：data/server.txt（"host port"）。换机只改那一行，
# 不要再散落到多个脚本里（2026-11-29 与 11-29 晚各踩过一次端口过期）。
SRV_FILE="$(dirname "$0")/../data/server.txt"
if [ -f "$SRV_FILE" ]; then
  read -r SRV_HOST SRV_PORT < "$SRV_FILE"
fi
HOST="${SSH_HOST:-root@${SRV_HOST:-connect.bjb2.seetacloud.com}}"
PORT="${SSH_PORT:-${SRV_PORT:-39895}}"
# checkpoints are grouped by the config that produced them (train_ours vs train_ours_ft),
# so the group must follow the config or the path silently points at the wrong tree.
GROUP="${3:-$([ "$CONFIG" = train_ours_ft ] && echo train_ours_ft || echo train_ours)}"
CKPT=/root/autodl-tmp/sla/ckpt/$GROUP/$TAG
LOG=/root/autodl-tmp/sla/logs/serve_${TAG//\//_}.log
# 对齐 ckpt 带 align_projector，必须用 SLA_ALIGN=1 重建同结构 policy，否则加载报树不匹配
ALIGN_ENV=""
case "$CKPT" in *align*) ALIGN_ENV="SLA_ALIGN=1";; esac

echo "== 检查 $CKPT"
if ! ssh -p "$PORT" "$HOST" "test -f $CKPT/_CHECKPOINT_METADATA && echo 存档 OK"; then
  echo "!! 没有这个 checkpoint"; exit 1
fi

echo "== 停旧服务（按监听端口，避免 pkill 匹配到自己的命令行）"
ssh -p "$PORT" "$HOST" '
  pkill -f "[s]erve_policy.py" && echo "   killed serve_policy" || echo "   没有 serve_policy 进程"
  sleep 6
  nvidia-smi --query-gpu=memory.used --format=csv,noheader
'

echo "== 启动 $TAG"
# SERVED_MODEL_EARLY: 先把实际加载的路径写进 served_model.txt，再等就绪。
# 之前这句在等待之后，脚本一旦被超时/中断就留下旧值，导致 run_v2 把模型标错
# （2026-11-28：ours12 的 5 集全被记成 ours11）
mkdir -p data
printf "%s\t%s\t%s\n" "$TAG" "$CONFIG" "$(date +%Y-%m-%d\ %H:%M)" > data/served_model.txt
ssh -p "$PORT" "$HOST" "cd /root/sla/SLA && setsid nohup env $ALIGN_ENV PYTHONPATH=src:/root/sla/SLA/packages/openpi-client/src \
  /root/autodl-tmp/sla/venv/bin/python scripts/serve_policy.py --port 8000 policy:checkpoint \
  --policy.config=$CONFIG --policy.dir=$CKPT > $LOG 2>&1 < /dev/null & sleep 6; echo    launched"

# RESOLVED: 以远端实际运行的进程为准，别信旧文件
RUNNING=$(ssh -p "$PORT" "$HOST" 'pgrep -af "[s]erve_policy.py" | grep -o "policy.dir=[^ ]*" | head -1 | cut -d= -f2')
[ -n "${RUNNING:-}" ] && CKPT="$RUNNING"
mkdir -p data; printf "%s\t%s\t%s\n" "${CKPT#/root/autodl-tmp/sla/ckpt/}" "actual" "$(date +%Y-%m-%d\ %H:%M)" > data/served_model.txt
echo "   实际加载：$CKPT"

echo "== 等服务就绪（最多 240 s）"
for i in $(seq 1 48); do
  sleep 5
  if ssh -p "$PORT" "$HOST" "grep -q 'server listening' $LOG 2>/dev/null"; then
    echo "   就绪（$((i*5)) s）"; ready=1; break
  fi
done
[ "${ready:-0}" = 1 ] || { echo "!! 超时，看 $LOG"; ssh -p "$PORT" "$HOST" "tail -5 $LOG"; exit 1; }

echo "== 显存"; ssh -p "$PORT" "$HOST" 'nvidia-smi --query-gpu=memory.used --format=csv,noheader'

echo "== 记录当前模型"; mkdir -p data; printf "%s\t%s\t%s\n" "$TAG" "$CONFIG" "$(date +%Y-%m-%d\ %H:%M)" > data/served_model.txt; echo "   data/served_model.txt = $TAG ($CONFIG)"

echo "== 开隧道"; ./scripts/tunnel.sh

echo "== 自检"; python3 scripts/health.py --no-arm
