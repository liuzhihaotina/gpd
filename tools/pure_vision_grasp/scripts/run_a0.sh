#!/usr/bin/env bash
# A0: tests + offline Jacobian fit report. No robot contact.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DATA_ROOT="${DATA_ROOT:-/ws/tools/arm_visual_servo_external/data/tmp}"
OUT_DIR="${OUT_DIR:-$HERE/data/a0_jacobian_fit_20261027}"
STAMP="$(date +%Y%m%d_%H%M%S)"
LOG="$HERE/log/a0_${STAMP}.log"

mkdir -p "$HERE/log" "$OUT_DIR"

{
  echo "=== A0 $(date -Is) ==="
  echo "data_root=$DATA_ROOT"
  echo "out_dir=$OUT_DIR"
  echo "--- tests ---"
  PYTHONPATH="$HERE/src" python3 -m unittest discover -s "$HERE/tests" -q
  echo "--- fit ---"
  PYTHONPATH="$HERE/src" python3 -m pure_vision_grasp.jacobian_fit \
    --data-root "$DATA_ROOT" --out-dir "$OUT_DIR"
  echo "=== done ==="
} 2>&1 | tee "$LOG"

echo "log: $LOG"
