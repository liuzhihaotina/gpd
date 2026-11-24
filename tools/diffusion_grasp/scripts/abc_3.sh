#!/usr/bin/env bash
# 三集对比：左 / 中 / 右 各放一次，每集之间停下来等你挪软管。
#   ./scripts/abc_3.sh                 # 用当前服务的模型
# 每集会打印：物体高度（模型实际用到的第 7 维）、闭爪 ID5/ID4、指尖离桌面
set -u
cd "$(dirname "$0")/.."

# 第 7 维（物体高度）固定成本物体的真值，排除"自动测高不准"这个干扰，
# 这一轮只回答一个问题：模型会不会用"高度"这个通道。
#   H_MM=12 ./scripts/abc_3.sh        # 软管约 12 mm
#   H_MM=30 ./scripts/abc_3.sh        # 30 mm 方块
H_MM="${H_MM:-12}"

for i in 1 2 3; do
  case $i in
    1) side="左";; 2) side="中";; 3) side="右";;
  esac
  echo
  echo "=================================================================="
  echo "第 $i 集：把软管放到【${side}】（左 → 中 → 右），摆好后按回车"
  echo "=================================================================="
  read -r _

  echo "--- 看一眼摆位（相机横向 x）"
  python3 scripts/scene_bg.py --objects --tier 2>&1 | tail -2

  echo "--- 开跑（喂给模型的高度固定为 ${H_MM} mm；要闭爪时按回车；最后问'起来了吗'请如实答 y/n）"
  # 不做 grep：过滤会把 "回车=执行 a=之后全自动 c=闭爪 q=停" 这类交互提示一起吞掉，
  # 看起来就像卡住不动（2026-11-24 用户反馈）。全部输出直给终端，同时存日志。
  LOG="data/validation/abc3_$(date +%Y%m%d).log"
  python3 scripts/run_v2.py --policy remote --object any_new_object --skip-detect \
    --no-close-fix --no-path-fix --no-servo --steps 60 --chunk 2 --blend 4 \
    --tip-height-log --object-height-mm "$H_MM" 2>&1 | tee -a "$LOG"

  echo "--- 本集结束，按回车进入下一集"
  read -r _
done
echo "三集完成。汇总："
python3 scripts/eval_round_report.py --since "$(date +%Y%m%d)" 2>/dev/null | tail -12
