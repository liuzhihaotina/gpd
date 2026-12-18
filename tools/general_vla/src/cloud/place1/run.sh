#!/usr/bin/env bash
# Run inside a dedicated place1/ directory on the data volume. No edits to shared SLA.
set -euo pipefail
cd "$(dirname "$(realpath "$0")")/.."
SLA=${SLA_SRC:-/root/sla/SLA}
PY=${SLA_PY:-/root/autodl-tmp/sla/venv/bin/python}
export TMPDIR=$PWD/tmp OPENPI_DATA_HOME=$PWD/cache/openpi CUDA_CACHE_PATH=$PWD/cache/cuda
export XDG_CACHE_HOME=$PWD/cache HF_HOME=$PWD/cache/hf JAX_COMPILATION_CACHE_DIR=$PWD/cache/jax
export PYTHONDONTWRITEBYTECODE=1 WANDB_MODE=disabled OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export PYTHONPATH="$SLA/src:$SLA/scripts:$PWD/code" XLA_PYTHON_CLIENT_MEM_FRACTION=0.92
# 32 GB card: build the 3.35B host-side fp32 state before casting to bf16.
export SLA_INIT_CPU=1
mkdir -p tmp logs cache ckpt "$OPENPI_DATA_HOME"
if [[ ! -f $OPENPI_DATA_HOME/big_vision/paligemma_tokenizer.model ]]; then
    cp -an "$HOME/.cache/openpi/big_vision" "$OPENPI_DATA_HOME/"
fi
exec 9>run.lock
flock -n 9 || { echo 'place1 already running'; exit 1; }
[[ $(df -B1 --output=avail . | tail -1) -gt 10737418240 ]]
[[ $(df -B1 --output=avail / | tail -1) -gt 3221225472 ]]
if [[ ${1:-} == --check ]]; then
    export JAX_PLATFORMS=cpu
else
    unset JAX_PLATFORMS
    used=$(nvidia-smi --query-gpu=memory.used --format=csv,noheader,nounits)
    [[ $used =~ ^[0-9]+$ && $used -lt 128 ]] || { echo "GPU busy: $used MiB"; exit 1; }
    [[ -z $(nvidia-smi --query-compute-apps=pid --format=csv,noheader) ]] || exit 1
fi
exec "$PY" -u code/fit.py "$@"
