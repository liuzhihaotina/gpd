#!/usr/bin/env bash
# All no-authorization offline checks for the pure-vision track.
# Tests + A0 (single-axis Jacobian) + A0b (multi-axis held-out validation).
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DATA_ROOT="${DATA_ROOT:-/ws/tools/arm_visual_servo_external/data/tmp}"
STAMP="$(date +%Y%m%d_%H%M%S)"
LOG="$HERE/log/offline_${STAMP}.log"
mkdir -p "$HERE/log"

{
  echo "=== pure_vision_grasp offline $(date -Is) ==="
  echo "data_root=$DATA_ROOT"
  echo "--- tests ---"
  PYTHONPATH="$HERE/src:$HERE/tests" python3 -m unittest discover -s "$HERE/tests" -q
  echo "--- A0 single-axis Jacobian ---"
  PYTHONPATH="$HERE/src" python3 -m pure_vision_grasp.jacobian_fit \
    --data-root "$DATA_ROOT" --out-dir "$HERE/data/a0_jacobian_fit_20261027"
  echo "--- A0b multi-axis held-out validation ---"
  PYTHONPATH="$HERE/src" python3 -m pure_vision_grasp.evaluate \
    --data-root "$DATA_ROOT" --out-dir "$HERE/data/a0b_multiaxis_validation_20261027"
  echo "--- A2 replay through the shipped controller ---"
  PYTHONPATH="$HERE/src" python3 -m pure_vision_grasp.replay_servo \
    --data-root "$DATA_ROOT" --out "$HERE/data/a2_replay_20261027/report.json"
  echo "=== done ==="
} 2>&1 | tee "$LOG"

echo "log: $LOG"
