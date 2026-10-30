#!/bin/bash
# 跑一轮 DAgger 采集（位置N），模型默认用最新的
#   bash scripts/dagger_round.sh            # 位置3 + data/bc_v6/model.pt
#   bash scripts/dagger_round.sh 3 v7       # 位置3 + data/bc_v7/model.pt
#   bash scripts/dagger_round.sh 1          # 位置1
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT="$HERE/.."
POS="${1:-3}"
MODEL_TAG="${2:-}"

if [ -n "$MODEL_TAG" ]; then
  MODEL="$ROOT/data/bc_${MODEL_TAG}/model.pt"
else
  # 用最新一版
  MODEL=$(ls -dt "$ROOT"/data/bc_v*/model.pt 2>/dev/null | head -1)
fi
[ -f "$MODEL" ] || { echo "找不到模型: $MODEL"; exit 2; }

POS_DIR="$ROOT/data/抓取红木块序列集合/位置${POS}"
SEQ="$POS_DIR/动作序列_微调到能抓.md"
OUT=$(ls -dt "$POS_DIR"/采集_* 2>/dev/null | head -1)
[ -d "$OUT" ] || { echo "找不到会话目录（先采一轮数据）: $POS_DIR/采集_*"; exit 2; }
[ -f "$SEQ" ] || { echo "找不到序列: $SEQ"; exit 2; }

echo "模型: $MODEL"
echo "位置: 位置${POS}"
echo "序列: $SEQ"
echo "输出: $OUT"
echo
# 闭合只能由人敲 c。想测「策略自己会不会闭合」就加第二个参数 allowclose：
#   bash scripts/dagger_round.sh 3 v7            # 闭合必须我敲 c（默认）
#   bash scripts/dagger_round.sh 3 v7 allowclose # 让模型自己决定闭合
EXTRA=""
[ "${3:-}" = "allowclose" ] && EXTRA="--allow-model-close"
exec python3 "$HERE/dagger_collect.py" --model "$MODEL" --out-root "$OUT" \
     --sequence "$SEQ" --steps 20 $EXTRA
