#!/usr/bin/env bash
# 20_ood_precheck.sh — Kairos 前置判定：ours20a 在新物体上的真机成功率（20 trials × 3 物体）
#
# 用法（每个物体写成 name:color:height_mm，color 取 blue/green/navy/orange/purple/red/yellow）：
#   bash src/command/20_ood_precheck.sh "pink_hose:purple:18" "obj_b:yellow:22" "obj_c:red:30"
#   TRIALS=20 bash src/command/20_ood_precheck.sh ...         # 默认 20
#   前置：另开一个终端跑 src/command/19_serve_local_teacher.sh（本机 18000 教师服务）
#
# 设计：物体 3 个（非训练 17 类）为唯一变量；每物体 20 集，位置按 上排中→中排中→下排中 轮换；
#      prompt 固定 'grasp the object on the table'（ours20a 只认这个）；纯策略 FIX=none、CHUNK=2、BLEND=4（与既有评测同口径）。
# 产出：data/validation/ood_<时间戳>.log + 同目录 ood_<时间戳>.csv（逐集），末尾打印每物体成功率与判据。
set -uo pipefail
cd "$(dirname "$0")/../../diffusion_grasp"

DG="$(pwd)"
TRIALS="${TRIALS:-20}"
POS_NAME=("上排中" "中排中" "下排中")
POS_HINT=("u343 v125" "u343 v228" "u343 v332")
TS=$(date +%Y%m%d_%H%M%S)
LOG="data/validation/ood_${TS}.log"
CSV="data/validation/ood_${TS}.csv"
mkdir -p data/validation
echo "object,trial,position,success,id1_closed,served_model" > "$CSV"

[ $# -ge 1 ] || { echo "用法: bash 20_ood_precheck.sh \"name:color:height_mm\" ..."; exit 2; }

echo "== 前置检查：本机教师服务 :18000"
curl -s -m 5 --noproxy '*' http://127.0.0.1:18000/healthz >/dev/null || {
  echo "!! 18000 无教师服务，先跑: bash /home/dir/ws/tools/general_vla/src/command/19_serve_local_teacher.sh"; exit 1; }

# 为新物体补 profile（颜色/面积阈值必要；close_id5_offset 不猜，取 0 并标 ood）
python3 - "$@" <<'PY'
import json, sys
from pathlib import Path
p = Path('data/object_profiles.json')
prof = json.loads(p.read_text())
for spec in sys.argv[1:]:
    name, color, height = (spec.split(':') + [None, None])[:3]
    if name in prof and prof[name].get('status') != 'ood':
        sys.exit(f'!! {name} 已是训练类物体，不能当 OOD 用：{prof[name]}')
    prof[name] = {"color": color, "hsv": None, "close_id5_offset": 0,
                  "servo_u": 394, "servo_v": 338, "min_area": 300,
                  "w_range": [40, 140], "note": "OOD precheck object",
                  "status": "ood", "height_mm": float(height) if height else None}
p.write_text(json.dumps(prof, indent=1, ensure_ascii=False))
print('profiles ok:', [s.split(':')[0] for s in sys.argv[1:]])
PY

echo "== OOD 前置：$# 物体 × $TRIALS 集，日志 $LOG"
echo "   固定 prompt: grasp the object on the table ; FIX=none CHUNK=2 BLEND=4 DEPTH_SLOT=depth"

for spec in "$@"; do
  name="${spec%%:*}"; rest="${spec#*:}"; color="${rest%%:*}"; sep=":"; h="${rest#*:}"
  [ "$h" = "$rest" ] && h=""
  echo
  echo "################ 物体 $name（color=$color height=${h:-自动}）################"
  ok=0; done_n=0; skip_n=0
  for i in $(seq 1 "$TRIALS"); do
    idx=$(( (i - 1) % ${#POS_NAME[@]} ))
    read -r -p "【$name】第 $i/$TRIALS 集 → 摆到【${POS_NAME[$idx]}】（${POS_HINT[$idx]}），回车跑，q 退出本物体 > " a
    [ "${a:-}" = "q" ] && { echo "   本物体中止（已跑 $done_n）"; break; }
    { echo "===== $name 第 $i 集（${POS_NAME[$idx]}）====="; } >> "$LOG"
    hflag=(); [ -n "$h" ] && hflag=(--object-height-mm "$h")
    python3 scripts/run_v2.py --policy remote --server 127.0.0.1:18000 \
      --steps 60 --object "$name" --ext-policy auto --save-ext --z-min-mm 10 \
      --chunk 2 --depth-slot depth --blend 4 --blend-tau 1.0 --tip-height-log \
      --no-close-fix --no-path-fix --no-servo --skip-detect \
      --servo-color "$color" --servo-min-area 300 --close-id5-offset 0 "${hflag[@]}" \
      2>&1 | tee -a "$LOG"
    code=${PIPESTATUS[0]}
    # 取本集结果
    last=$(ls -dt data/real_runs/v2_* 2>/dev/null | head -1)
    res="-"; id1="-"; model="-"
    if [ -f "$last/result.json" ]; then
      read -r res id1 model < <(python3 -c "
import json,sys
r=json.load(open('$last/result.json'))
print(str(r.get('success')), r.get('id1_after_close') or '-', (r.get('served_model') or '-'))" 2>/dev/null)
    fi
    echo "$name,$i,${POS_NAME[$idx]},$res,$id1,$model" >> "$CSV"
    done_n=$((done_n+1)); [ "$res" = "True" ] && ok=$((ok+1))
    [ "$code" -ne 0 ] && echo "   !! 本集异常退出（code $code），已记账，继续下一集"
  done
  echo "   == $name: $ok/$done_n 成功（计划 $TRIALS）"
done

echo
echo "================== 汇总（$CSV） =================="
python3 - "$CSV" <<'PY'
import csv, sys, collections
rows = list(csv.DictReader(open(sys.argv[1])))
by = collections.OrderedDict()
for r in rows:
    by.setdefault(r['object'], []).append(r['success'])
decided = {k: [s for s in v if s in ('True','False')] for k, v in by.items()}
for k, v in by.items():
    d = decided[k]; ok = sum(1 for s in d if s == 'True')
    rate = f"{ok}/{len(d)} = {ok/len(d)*100:.0f}%" if d else "无判定"
    print(f"  {k:24s} {rate:16s} (总 {len(v)} 集)")
allv = [s for v in decided.values() for s in v]
if allv:
    ok = sum(1 for s in allv if s == 'True')
    print(f"  {'合计':24s} {ok}/{len(allv)} = {ok/len(allv)*100:.0f}%")
print()
print("  判据（对比 ours20a 已教学物体基线 4/6 = 67%）：")
print("    OOD 成功率 ≈ 基线（差距 <10pp）→ 瓶颈在数据不在底座，不投 Kairos")
print("    OOD 成功率 明显更低（差距 >20pp）→ 底座确实卡住，才值得走 Kairos G0–G5")
PY
echo "逐集明细：$CSV"
