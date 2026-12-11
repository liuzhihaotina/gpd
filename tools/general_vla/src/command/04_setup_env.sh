#!/usr/bin/env bash
# 04_setup_env.sh — P2 前置：独立 venv（python3.11），torch cu128（sm_120），jax 仅 CPU（转换用），
# openpi 依赖显式安装（绕开 jax[cuda12] 与 torch 默认 cu126），transformers 补丁（--remove-destination 防 uv 缓存污染）
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p log
LOG="log/04_setup_env_$(date +%Y%m%d_%H%M%S).log"
exec > >(tee "$LOG") 2>&1

export https_proxy=http://127.0.0.1:7890 http_proxy=http://127.0.0.1:7890
export UV_HTTP_TIMEOUT=600
OPENPI=third_party/openpi
# 直连优先（实测更快），代理兜底
uvx_install() { env -u https_proxy -u http_proxy uv pip install "$@" || uv pip install "$@"; }

[ -d .venv ] || uv venv --python 3.11 .venv
source .venv/bin/activate

echo "== install openpi (no deps) + explicit deps =="
uvx_install -e "$OPENPI" --no-deps
uvx_install \
  "augmax>=0.3.4" \
  "dm-tree>=0.1.8" "einops>=0.8.0" "equinox>=0.11.8" "flatbuffers>=24.3.25" \
  "flax==0.10.2" "fsspec[gcs]>=2024.6.0" "imageio>=2.36.1" \
  "jax==0.5.3" "jaxtyping==0.2.36" "ml_collections==1.0.0" \
  "numpy>=1.22.4,<2.0.0" "numpydantic>=1.6.6" "opencv-python>=4.10.0.84" \
  "openpi-client" "orbax-checkpoint==0.11.13" "pillow>=11.0.0" \
  "sentencepiece>=0.2.0" "tqdm-loggable>=0.2" "typing-extensions>=4.12.2" \
  "tyro>=0.9.5" "filelock>=3.16.1" "beartype==0.19.0" "chex==0.1.90" \
  "treescope>=0.1.7" "transformers==4.53.2" "rich>=14.0.0" "polars>=1.30.0"
# lerobot 钉 openpi uv.lock 的 git rev（0.4.x 结构变了，lerobot.common 不存在）
https_proxy=http://127.0.0.1:7890 uv pip install "lerobot @ git+https://github.com/huggingface/lerobot@0cf864870cf29f4738d3ade893e6fd13fbd7cdb5"

echo "== torch cu128 (sm_120) =="
install_torch() { uv cache clean torch nvidia-cudnn-cu12 nvidia-cusolver-cu12 nvidia-curand-cu12 nvidia-cublas-cu12 nvidia-nccl-cu12 nvidia-cusparselt-cu12 nvidia-cufft-cu12 nvidia-cusparse-cu12 nvidia-nvshmem-cu12 triton 2>/dev/null || true; uv pip install "torch==$1" --index-url https://download.pytorch.org/whl/cu128; }
smoke() {
  python - <<'PY'
import torch
assert torch.cuda.is_available(), "cuda unavailable"
cap = torch.cuda.get_device_capability(0)
x = torch.randn(256, 256, device="cuda"); (x @ x).sum().item(); torch.cuda.synchronize()
print("torch", torch.__version__, "cap", cap, "smoke OK")
PY
}
if smoke; then
  echo "existing torch OK, skip install"
else
  echo "install torch 2.10.0+cu128 via proxy (direct pytorch.org 大文件频繁 TLS 断流)"
  install_torch 2.10.0+cu128 || { echo "FATAL: torch install failed"; exit 1; }
  smoke || { echo "FATAL: torch smoke failed"; exit 1; }
fi

echo "== transformers patches (break hardlinks) =="
SP=$(python -c "import transformers, os; print(os.path.dirname(transformers.__file__))")
cp --remove-destination -r "$OPENPI"/src/openpi/models_pytorch/transformers_replace/* "$SP"/
python -c "import transformers; print('transformers', transformers.__version__)"

echo "== openpi import + config smoke =="
python - <<'PY'
from openpi.training import config as _config
c = _config.get_config("pi05_droid")
print("config pi05_droid OK:", c.name, "action_horizon", c.model.action_horizon)
import openpi.models_pytorch.pi0_pytorch as p
print("pi0_pytorch import OK")
PY
echo "== DONE =="
