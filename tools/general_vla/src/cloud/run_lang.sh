#!/bin/bash
# run_lang.sh — SLA_base + 语言多样 LoRA（lang1）。5090 32GB，LoRA batch8 约 1.3s/step。
# 10000 步约 3.6h，save 5000 → ckpt/train_ours_lang/lang1/{4999,9999}
# 启动后必须核对首行数据统计（train/val/holdout/transitions），不符即停。
set -euo pipefail
cd /root/sla/SLA
PY=/root/autodl-tmp/sla/venv/bin/python
mkdir -p /root/autodl-tmp/sla/logs
TS=$(date +%Y%m%d_%H%M%S)
LOG=/root/autodl-tmp/sla/logs/lang1_${TS}.log
# 旧产物防误用：lang1 目录若存在即中止
if [ -d /root/autodl-tmp/sla/ckpt/train_ours_lang/lang1 ]; then
  echo "FATAL: ckpt/train_ours_lang/lang1 exists, rename first"; exit 1
fi
PYTHONPATH=src SLA_STEPS=10000 XLA_PYTHON_CLIENT_MEM_FRACTION=0.92 \
  setsid nohup "$PY" scripts/train.py train_ours_lang --exp_name lang1 --save-interval 5000 \
  > "$LOG" 2>&1 &
echo "launched pid=$! log=$LOG"
sleep 20
head -30 "$LOG"
