#!/usr/bin/env bash
# 25_data_stats.sh — 重新生成《数据分布》文档（docs/plan/40_多样任务采集/数据分布.md）
# 每次 22 采完批后跑一次；--print 只看不写
set -uo pipefail
GV="$(cd "$(dirname "$0")/../.." && pwd)"
exec python3 "$GV/src/data_stats.py" "$@"
