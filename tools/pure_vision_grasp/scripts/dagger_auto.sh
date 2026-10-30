#!/bin/bash
# 全自动 DAgger：跑 N 集，每集「策略驱动 → 自动闭合 → 抬升自检 → 打标签 → 复位」
# 人只需看着，不用敲任何键。
#
#   bash scripts/dagger_auto.sh 8          # 位置3 + 最新模型，跑 8 集
#   bash scripts/dagger_auto.sh 8 3 v6     # 指定位置和模型
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT="$HERE/.."
N="${1:-8}"
POS="${2:-3}"
TAG="${3:-}"

MODEL=$([ -n "$TAG" ] && echo "$ROOT/data/bc_${TAG}/model.pt" || ls -dt "$ROOT"/data/bc_v*/model.pt | head -1)
POS_DIR="$ROOT/data/抓取红木块序列集合/位置${POS}"
SEQ="$POS_DIR/动作序列_微调到能抓.md"
OUT=$(ls -dt "$POS_DIR"/采集_* | head -1)

for f in "$MODEL" "$SEQ"; do [ -f "$f" ] || { echo "缺文件: $f"; exit 2; }; done
[ -d "$OUT" ] || { echo "缺会话目录: $POS_DIR/采集_*"; exit 2; }

echo "模型 $MODEL"
echo "位置 位置${POS}   输出 $OUT"
echo "跑 ${N} 集；中途 Ctrl-C 随时可停（机械臂会停在原处）"
echo

ok=0; fail=0; unknown=0
for i in $(seq 1 "$N"); do
  echo "=== 第 $i / $N 集 ==="
  python3 "$HERE/dagger_collect.py" --model "$MODEL" --out-root "$OUT" \
      --sequence "$SEQ" --steps 20 --auto
  rc=$?
  d=$(ls -dt "$OUT"/dagger_* | head -1)
  s=$(python3 -c "
import json,sys
try: print(json.load(open('$d/label.json'))['success'])
except Exception: print('None')")
  case "$s" in
    True)  ok=$((ok+1));;
    False) fail=$((fail+1));;
    *)     unknown=$((unknown+1));;
  esac
  echo "  → $d  success=$s"
  echo
  sleep 2
done

echo "完成：成功 $ok  失败 $fail  未判定 $unknown"
echo "下一步："
echo "  python3 scripts/organize_dataset.py \"$OUT\""
echo "  python3 scripts/merge_datasets.py data/抓取红木块序列集合"
echo "  python3 scripts/train_bc.py --train-pos 1,2,3 --val 5 --epochs 400 --prev-action --out data/bc_v7"
