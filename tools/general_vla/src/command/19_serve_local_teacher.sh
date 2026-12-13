#!/usr/bin/env bash
# 19_serve_local_teacher.sh — 230 本机直起 ours20a 教师 websocket 服务（不走云端、不走隧道）
# 用法: bash src/command/19_serve_local_teacher.sh [port]   # 默认 18000，与 diffusion_grasp 的 run_v2 --server 对齐
# 说明: 本机 JAX 0.6.2 + CUDA (sm_120 实测可用)，加载 ours20a/29999 约 6s，稳态 p50 ~154ms
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p log
LOG="log/19_serve_local_$(date +%Y%m%d_%H%M%S).log"
exec > >(tee "$LOG") 2>&1
PORT=${1:-18000}
DG=/home/dir/ws/tools/diffusion_grasp
unset https_proxy http_proxy
export XLA_PYTHON_CLIENT_MEM_FRACTION=0.8
export PYTHONPATH="$DG/third_party/SLA/src"
echo "serving ours20a/29999 on :$PORT (local JAX, config train_ours)"
exec python3 "$DG/third_party/SLA/scripts/serve_policy.py" \
  --port "$PORT" policy:checkpoint \
  --policy.config=train_ours \
  --policy.dir="$DG/models/ours20a_29999"
