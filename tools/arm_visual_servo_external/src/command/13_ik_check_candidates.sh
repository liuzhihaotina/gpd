#!/usr/bin/env bash
set -euo pipefail
exec python3 "$(dirname "$0")/13_ik_check_candidates.py" "$@"
