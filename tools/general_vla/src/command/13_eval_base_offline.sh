#!/usr/bin/env bash
# 13_eval_base_offline.sh — pi05_base 零样本对照（停 droid 服务腾显存 → 进程内评测 → 恢复 droid 服务）
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p log
LOG="log/13_eval_base_$(date +%Y%m%d_%H%M%S).log"
exec > >(tee "$LOG") 2>&1
source .venv/bin/activate
unset https_proxy http_proxy

echo "== stop droid server =="
pkill -f '[s]erve_policy.py' || true
sleep 5
nvidia-smi --query-gpu=memory.used --format=csv,noheader

python src/eval_pi05_base_offline.py

echo "== restore droid server =="
setsid nohup bash src/command/08_serve_policy.sh >/dev/null 2>&1 &
sleep 3
echo "== DONE =="
