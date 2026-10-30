#!/bin/bash
# 未采过位置的泛化测试：全自动跑一遍，人只在旁边看
#
#   bash scripts/test_unseen.sh            # 用最新模型
#   bash scripts/test_unseen.sh v10        # 指定版本
#
# 特点：
#   * 不传 --sequence（新位置没有手调序列，也就没有「抓取位」提示）
#   * --auto：每步自动采纳策略动作，不用按回车
#   * --allow-model-close：**允许模型自己决定闭合**——这正是要测的东西
#   * 不纠正、不接管：这次就是看它自己能不能找到木块并夹住
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT="$HERE/.."
TAG="${1:-}"
MODEL=$([ -n "$TAG" ] && echo "$ROOT/data/bc_${TAG}/model.pt" || ls -dt "$ROOT"/data/bc_v*/model.pt | head -1)
OUT="$ROOT/data/未采位置测试"
mkdir -p "$OUT"
[ -f "$MODEL" ] || { echo "找不到模型: $MODEL"; exit 2; }

cat <<MSG
未采位置测试
  模型：$MODEL
  输出：$OUT
  流程：策略每步自动执行，**它自己决定何时闭合**；你只需要看着
  看什么：
    1) 它有没有往回/往外跑（说明把这里认成了别的位置）
    2) 有没有抬 ID4（位置1/2 从不抬，只有位置3 抬）
    3) close 那一列何时超过 0.5
  想中止：Ctrl-C，机械臂停在原处
MSG
echo
exec python3 "$HERE/dagger_collect.py" --model "$MODEL" --out-root "$OUT" \
     --steps 20 --auto --allow-model-close --tag unseen
