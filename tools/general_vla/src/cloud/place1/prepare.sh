#!/usr/bin/env bash
# Remote unattended preflight -> training. Runs only in our place1 directory.
set -euo pipefail
cd "$(dirname "$(realpath "$0")")/.."
export SLA_SRC=${SLA_SRC:-/root/sla/SLA}
export SLA_PY=${SLA_PY:-/root/autodl-tmp/sla/venv/bin/python}
export PYTHONPATH="$SLA_SRC/src:$SLA_SRC/scripts:$PWD/code"
export TMPDIR=$PWD/tmp OPENPI_DATA_HOME=$PWD/cache/openpi JAX_PLATFORMS=cpu
mkdir -p logs tmp
if pgrep -af 'code/(fit|place_data)\.py|bash code/run\.sh' | grep -vE 'pgrep|bash code/prepare\.sh'; then
  echo "place1 already active"; exit 0
fi
bash code/run.sh --check > logs/check.log 2>&1
echo CHECK_OK >> logs/check.log
"$SLA_PY" -u code/check.py > logs/resume-check.log 2>&1
echo RESUME_OK >> logs/resume-check.log
setsid nohup bash code/run.sh --start > logs/train.log 2>&1 < /dev/null &
echo $! > logs/train.pid
echo "STARTED $(cat logs/train.pid) $(date -Is)"
