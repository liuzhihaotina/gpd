#!/usr/bin/env bash
# 验收复测：橘子右列 5 集、橘子中列 5 集、红木块 5 集（每批之间暂停换物体）。
#
#   ./scripts/validate_15.sh
#
# 全程只用当前参数，不改任何东西 —— 目的就是拿到一个可复现的成功率。
set -uo pipefail
cd "$(dirname "$0")/.."

pause() {
  echo
  echo "------------------------------------------------------------"
  echo "$1"
  echo "------------------------------------------------------------"
  read -r -p "摆好后按回车开始，q 退出 > " ans
  [ "${ans:-}" = "q" ] && exit 0
  return 0
}

pause "第 1 批：小橘子放到【右列】（画面右侧，木块 u 应约 470-580）"
./scripts/validate_round.sh orange 5

pause "第 2 批：小橘子放到【中列】（画面中间，木块 u 应约 260-420）"
./scripts/validate_round.sh orange 5

pause "第 3 批：换成【红木块 30mm】，放中间偏右"
./scripts/validate_round.sh block 5

echo
echo "================ 三批汇总 ================"
python3 scripts/summarize_runs.py --since "$(date +%Y%m%d)"
