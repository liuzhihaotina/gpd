#!/usr/bin/env bash
# 07_bench_infer.sh — P2/Q3 基准：bf16 峰值显存 / 单帧延迟（前缀与去噪分开计）/ 去噪 10 vs 3 步
# 口径: batch=1, warm-up 3 次后计时, 20 次取均值/p50/p95; cuda event 钩子拆分 paligemma(前缀) vs gemma_expert(去噪)
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p log
LOG="log/07_bench_$(date +%Y%m%d_%H%M%S).log"
exec > >(tee "$LOG") 2>&1
source .venv/bin/activate

CKPT=${CKPT:-/home/dir/models/pi05_droid_pytorch}
python - "$CKPT" <<'PY'
import json, sys, time, statistics
import numpy as np, torch
from openpi.training import config as _config
from openpi.policies import policy_config
from openpi.policies.droid_policy import make_droid_example

ckpt = sys.argv[1]
cfg = _config.get_config("pi05_droid")
obs = make_droid_example()

# cuda-event timers: hook wrapper forward; prefix call has past_key_values=None, denoise calls pass cache
timings = {"prefix": [], "denoise": []}
hooks = []
def add_hook(mod):
    st = {}
    def pre(m, a, kw):
        torch.cuda.synchronize(); st["t"] = time.perf_counter()
        st["key"] = "prefix" if kw.get("past_key_values") is None else "denoise"
    def post(m, a, o):
        torch.cuda.synchronize(); timings[st["key"]].append(time.perf_counter() - st["t"])
    hooks.append(mod.register_forward_pre_hook(pre, with_kwargs=True))
    hooks.append(mod.register_forward_hook(post))

results = {}
for steps in (10, 3):
    policy = policy_config.create_trained_policy(cfg, ckpt, sample_kwargs={"num_steps": steps})
    model = policy._model
    for h in hooks: h.remove()
    hooks.clear(); timings["prefix"].clear(); timings["denoise"].clear()
    add_hook(model.paligemma_with_expert)
    for _ in range(3): policy.infer(obs)          # warm-up
    torch.cuda.reset_peak_memory_stats(); torch.cuda.synchronize()
    lat = []
    for _ in range(20):
        t0 = time.perf_counter(); policy.infer(obs); torch.cuda.synchronize()
        lat.append((time.perf_counter() - t0) * 1000)
    peak = torch.cuda.max_memory_allocated() / 2**30
    results[f"steps{steps}"] = {
        "latency_ms_mean": round(statistics.mean(lat), 1),
        "latency_ms_p50": round(statistics.median(lat), 1),
        "latency_ms_p95": round(sorted(lat)[18], 1),
        "prefix_ms_mean": round(statistics.mean(timings["prefix"]) * 1000, 1) if timings["prefix"] else None,
        "denoise_ms_mean": round(statistics.mean(timings["denoise"]) * 1000, 1) if timings["denoise"] else None,
        "denoise_calls_per_infer": round(len(timings["denoise"]) / 20, 1),
        "peak_vram_GiB": round(peak, 2),
    }
    print(f"steps={steps}:", json.dumps(results[f"steps{steps}"]))
    del policy, model
    torch.cuda.empty_cache()

import subprocess
smi = subprocess.run(["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader"], capture_output=True, text=True).stdout.strip()
results["nvidia_smi_used_after"] = smi

# eager pass for prefix/denoise split (sample_actions calls .forward directly, bypassing hooks; monkeypatch instead)
object.__setattr__(cfg.model, "pytorch_compile_mode", None)  # frozen dataclass
policy = policy_config.create_trained_policy(cfg, ckpt, sample_kwargs={"num_steps": 10})
model = policy._model
wrapper = model.paligemma_with_expert
orig_forward = wrapper.forward
def timed_forward(*a, **kw):
    torch.cuda.synchronize(); t0 = time.perf_counter()
    key = "prefix" if kw.get("past_key_values") is None else "denoise"
    r = orig_forward(*a, **kw)
    torch.cuda.synchronize(); timings[key].append(time.perf_counter() - t0)
    return r
wrapper.forward = timed_forward
for _ in range(3): policy.infer(obs)
timings["prefix"].clear(); timings["denoise"].clear()
lat = []
for _ in range(10):
    t0 = time.perf_counter(); policy.infer(obs); torch.cuda.synchronize()
    lat.append((time.perf_counter() - t0) * 1000)
results["eager_steps10_split"] = {
    "latency_ms_mean": round(statistics.mean(lat), 1),
    "prefix_ms_mean": round(statistics.mean(timings["prefix"]) * 1000, 1) if timings["prefix"] else None,
    "denoise_ms_mean": round(statistics.mean(timings["denoise"]) * 1000, 1) if timings["denoise"] else None,
    "denoise_calls_per_infer": round(len(timings["denoise"]) / 10, 1),
    "note": "eager (no compile), hooks fire; compiled production latency above",
}
print("eager_split:", json.dumps(results["eager_steps10_split"]))

results["ckpt"] = ckpt
results["口径"] = "batch1, warmup3, n20, cuda-event submodule split"
print("RESULT_JSON:", json.dumps(results, ensure_ascii=False))
PY
echo "== DONE =="
