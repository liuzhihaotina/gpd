#!/usr/bin/env bash
# 09_smoke_client.sh — P4 冒烟：openpi-client websocket 连本地 serve_policy，跑通一次推理往返
# 前置: 08_serve_policy.sh 已在跑（默认 :8000）
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p log
LOG="log/09_smoke_client_$(date +%Y%m%d_%H%M%S).log"
exec > >(tee "$LOG") 2>&1
source .venv/bin/activate
unset https_proxy http_proxy

python - <<'PY'
import time, numpy as np
from openpi_client import websocket_client_policy
from openpi.policies.droid_policy import make_droid_example

c = websocket_client_policy.WebsocketClientPolicy(host="127.0.0.1", port=8000)
obs = make_droid_example()
# 客户端约定: 图像 uint8 HWC, state 原始值服务端归一化
for i in range(3):
    t0 = time.perf_counter()
    r = c.infer(obs)
    dt = (time.perf_counter() - t0) * 1000
    a = np.asarray(r["actions"])
    print(f"infer#{i}: {dt:.0f}ms actions shape={a.shape} dtype={a.dtype} range=[{a.min():.3f},{a.max():.3f}]")
print("SMOKE OK")
PY
echo "== DONE =="
