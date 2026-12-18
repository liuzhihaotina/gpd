#!/usr/bin/env bash
# 28_serve_place1.sh — 230 本机 place1/2000 本地 JAX websocket 服务（不杀旧 18000 服务）
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p log
LOG="log/28_serve_place1_$(date +%Y%m%d_%H%M%S).log"
exec > >(tee "$LOG") 2>&1
PORT=${1:-18001}
DG=/home/dir/ws/tools/diffusion_grasp
CKPT=${CKPT:-/home/dir/models/place1_2000}
unset https_proxy http_proxy
export PYTHONPATH="$DG/third_party/SLA/src:$DG/third_party/SLA/packages/openpi-client/src"
export XLA_PYTHON_CLIENT_MEM_FRACTION=0.8
# local 230 JAX; do not use the general_vla/.venv env unless asked
exec python3 "$DG/third_party/SLA/scripts/serve_policy.py" \
  --port "$PORT" policy:checkpoint --policy.config=train_ours_place \
  --policy.dir="$CKPT"
