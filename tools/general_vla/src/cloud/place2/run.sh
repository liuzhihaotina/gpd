#!/usr/bin/env bash
set -euo pipefail
cd /root/autodl-tmp/sla/place2
SLA=/root/sla/SLA
PY=/root/autodl-tmp/sla/venv/bin/python
export TMPDIR=$PWD/tmp OPENPI_DATA_HOME=/root/autodl-tmp/sla/place1/cache/openpi CUDA_CACHE_PATH=$PWD/cache/cuda
export XDG_CACHE_HOME=$PWD/cache HF_HOME=$PWD/cache/hf JAX_COMPILATION_CACHE_DIR=$PWD/cache/jax
export PYTHONDONTWRITEBYTECODE=1 WANDB_MODE=disabled OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export PYTHONPATH="$SLA/src:$SLA/scripts:$PWD/code" XLA_PYTHON_CLIENT_MEM_FRACTION=0.92 SLA_INIT_CPU=1
mkdir -p tmp logs ckpt cache
if [[ ${1:-} == --check ]]; then export JAX_PLATFORMS=cpu; else
  unset JAX_PLATFORMS
  used=$(nvidia-smi --query-gpu=memory.used --format=csv,noheader,nounits)
  [[ $used =~ ^[0-9]+$ && $used -lt 128 ]] || { echo "GPU busy: $used"; exit 1; }
  [[ -z $(nvidia-smi --query-compute-apps=pid --format=csv,noheader) ]] || exit 1
fi
exec flock -n run.lock "$PY" -u code/train_place2.py "$@"
