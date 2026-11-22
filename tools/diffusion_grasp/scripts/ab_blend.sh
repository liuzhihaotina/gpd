#!/usr/bin/env bash
# A/B the inference-side chunk blending on the robot, alternating A and B each round so that
# drift (light, battery, table) hits both arms equally.
#
#   ./scripts/ab_blend.sh red_block_30mm 6          # 6 rounds = 6 episodes per arm
#   ./scripts/ab_blend.sh green_block_30mm 6 --tau 0.5
#
# Arm A = BLEND=0 (current behaviour), arm B = BLEND=4 (temporal ensembling).
# Puts the summary in data/validation/ab_blend_<object>_<time>.md
set -uo pipefail
cd "$(dirname "$0")/.."

obj="${1:?用法: $0 <object> <rounds> [--tau T]}"
rounds="${2:?用法: $0 <object> <rounds> [--tau T]}"
tau=1.0
[ "${3:-}" = "--tau" ] && tau="${4:-1.0}"

blend_b=4
list_a=$(mktemp); list_b=$(mktemp)
trap 'rm -f "$list_a" "$list_b"' EXIT

echo "== A/B：$obj  A=BLEND 0   B=BLEND $blend_b (tau $tau)   $rounds 轮"
echo "== 每一轮先 A 后 B；物体摆位尽量一致（建议同一个点重复）"
echo

for r in $(seq 1 "$rounds"); do
  for arm in A B; do
    if [ "$arm" = "A" ]; then bl=0; out="$list_a"; else bl=$blend_b; out="$list_b"; fi
    echo "=============== 第 $r 轮  $arm（BLEND=$bl） ==============="
    before=$(ls -d data/real_runs/v2_* 2>/dev/null | sort | tail -1)
    BLEND=$bl BLEND_TAU=$tau ./scripts/validate_round.sh "$obj" 1 || true
    after=$(ls -d data/real_runs/v2_* 2>/dev/null | sort | tail -1)
    [ "$after" != "$before" ] && echo "$after" >> "$out"
    echo
  done
done

python3 - "$obj" "$list_a" "$list_b" "$blend_b" <<'PY'
import json, sys
from pathlib import Path
obj, fa, fb, bb = sys.argv[1], Path(sys.argv[2]), Path(sys.argv[3]), sys.argv[4]

def stats(listfile):
    dirs = [l.strip() for l in listfile.read_text().split() if l.strip()]
    ok = n = 0
    ids, steps = [], []
    for d in dirs:
        rj = Path(d) / 'result.json'
        if not rj.exists():
            n += 1
            continue
        r = json.loads(rj.read_text())
        n += 1
        ok += bool(r.get('success'))
        if r.get('id1_after_close'):
            ids.append(r['id1_after_close'])
        st = Path(d) / 'steps.jsonl'
        if st.exists():
            steps.append(sum(1 for _ in st.open()))
    return n, ok, ids, steps

for name, f in (('A  BLEND=0', fa), (f'B  BLEND={bb}', fb)):
    n, ok, ids, steps = stats(f)
    idr = f'{min(ids)}-{max(ids)}' if ids else '-'
    st = f'{sum(steps) / len(steps):.1f}' if steps else '-'
    print(f'{name}   集数 {n}  成功 {ok}/{n}   闭爪 ID1 {idr}   平均步数 {st}')

print()
print('判据：B 比 A 明显好才算有效（12 集以上才有分辨率；3 集以内看运气）')
PY
