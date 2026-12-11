#!/usr/bin/env bash
# 08_serve_policy.sh — P4 websocket 推理服务（openpi 官方 serve_policy，PyTorch checkpoint 自动识别）
# 用法: bash src/command/08_serve_policy.sh [port]   # 默认 8000；机器人侧 openpi-client 连 ws://<230-ip>:<port>
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p log
LOG="log/08_serve_$(date +%Y%m%d_%H%M%S).log"
exec > >(tee "$LOG") 2>&1
source .venv/bin/activate
unset https_proxy http_proxy   # 本地服务不走代理

CKPT=${CKPT:-/home/dir/models/pi05_droid_pytorch}
PORT=${1:-8000}
echo "served_model: $CKPT (pi05_droid PyTorch bf16, openpi@215abfb)"
exec python third_party/openpi/scripts/serve_policy.py policy:checkpoint \
  --policy.config=pi05_droid \
  --policy.dir="$CKPT" \
  --port="$PORT"
