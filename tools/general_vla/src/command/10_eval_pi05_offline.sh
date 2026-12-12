#!/usr/bin/env bash
# 10_eval_pi05_offline.sh — P3 零样本离线对照（pi05_droid 经 :8000 vs 演示，eval_three_way 同口径）
# 前置: 08_serve_policy.sh 在跑
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p log
LOG="log/10_eval_pi05_$(date +%Y%m%d_%H%M%S).log"
exec > >(tee "$LOG") 2>&1
source .venv/bin/activate
unset https_proxy http_proxy
python src/eval_pi05_offline.py
echo "== DONE =="
