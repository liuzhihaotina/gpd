#!/bin/bash
# 容量扫描：设备原生策略（纯 BC，不用教师标签）在"深度行"数据上能到多大而不退化
#
# 用法（服务器上）：
#   cd /root/autodl-tmp/sla/distill && bash sweep_capacity.sh
#
# 前提：student_shards15d（深度行 4,872 行，15 通道）
# 产出：每个宽度一个 ckpt + 一份 eval 日志，最后打印汇总表
set -u
cd /root/autodl-tmp/sla/distill || exit 1
PY=/root/miniconda3/bin/python3
SHARDS=student_shards15d
HOLD=60

for w in 128 256 384; do
  for ep in 40; do
    name=cap_w${w}_e${ep}
    echo "== $name  $(date +%H:%M:%S)"
    $PY train_distill.py --shards $SHARDS --width $w --epochs $ep --kd 0 \
        --holdout-episodes $HOLD --out ck_$name > log_$name.txt 2>&1
    grep -E "^params|input channels" log_$name.txt | sed 's/^/   /'
    $PY eval_distill.py --ckpt ck_$name/student_safe_w$w.pt --shards student_shards15 \
        --holdout-episodes $HOLD --only-depth > eval_$name.txt 2>&1
    grep -E "student-demo|teacher-demo" eval_$name.txt | sed "s/^/   $name /"
    $PY export_onnx.py --ckpt ck_$name/student_safe_w$w.pt > exp_$name.txt 2>&1
    grep -E "MB|算子" exp_$name.txt | head -2 | sed "s/^/   $name /"
  done
done

echo
echo "== 汇总（student-demo 均值 pulse，深度留出行）"
for f in eval_cap_w*.txt; do
  [ -f "$f" ] || continue
  v=$(grep "student-demo" "$f" | awk '{print $NF}')
  echo "  ${f#eval_}  ->  $v"
done
echo DONE
