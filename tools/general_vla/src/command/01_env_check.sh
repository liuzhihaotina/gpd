#!/usr/bin/env bash
# 01_env_check.sh — P0 环境审计：GPU/驱动/torch/sm_120 算子/磁盘/代理
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p log
LOG="log/01_env_check_$(date +%Y%m%d_%H%M%S).log"
exec > >(tee "$LOG") 2>&1

echo "== date =="; date
echo "== host =="; hostname
echo "== gpu =="
nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv
echo "== disk =="
df -h /home/dir | tail -1
echo "== system python torch =="
python3 - <<'PY'
import sys, torch
print("python", sys.version.split()[0])
print("torch", torch.__version__, "cuda_available", torch.cuda.is_available())
if torch.cuda.is_available():
    print("device", torch.cuda.get_device_name(0), "capability", torch.cuda.get_device_capability(0))
    x = torch.randn(256, 256, device="cuda")
    y = (x @ x).sum().item()
    torch.cuda.synchronize()
    print("sm_120 matmul smoke:", "OK" if y == y else "FAIL")
    print("peak_mem_MB", round(torch.cuda.max_memory_allocated()/2**20, 1))
PY
echo "== other venvs =="
for v in /home/dir/ws/tools/diffusion_grasp/.venv_sla; do
  if [ -x "$v/bin/python" ]; then
    echo "-- $v"
    "$v/bin/python" -c "import torch; print('torch', torch.__version__)" 2>&1 | tail -1 || true
  fi
done
echo "== proxy / mirror connectivity (3 tries each) =="
for i in 1 2 3; do
  curl -s -m 8 -x http://127.0.0.1:7890 -o /dev/null -w "proxy7890 try$i:%{http_code}\n" https://api.github.com/zen || true
done
for i in 1 2 3; do
  curl -s -m 8 -o /dev/null -w "hf-mirror try$i:%{http_code}\n" https://hf-mirror.com || true
done
echo "== models dir =="
mkdir -p /home/dir/models
ls -la /home/dir/models
echo "== DONE =="
