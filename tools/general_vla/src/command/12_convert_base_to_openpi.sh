#!/usr/bin/env bash
# 12_convert_base_to_openpi.sh — lerobot/pi05_base(fp32) → openpi bf16，horizon 50，base 自己的 droid norm_stats
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p log
LOG="log/12_convert_base_$(date +%Y%m%d_%H%M%S).log"
exec > >(tee "$LOG") 2>&1
source .venv/bin/activate

SRC=/home/dir/models/lerobot_pi05_base
DST=/home/dir/models/pi05_base_pytorch
ASSETS=/home/dir/models/openpi_assets_base

python - "$SRC" "$DST" "$ASSETS" <<'PY'
import dataclasses, json, os, sys, datetime, shutil
import torch, safetensors, safetensors.torch
from openpi.training import config as _config
from openpi.models_pytorch.pi0_pytorch import PI0Pytorch

src, dst, assets = sys.argv[1], sys.argv[2], sys.argv[3]
base_cfg = _config.get_config("pi05_droid")
mcfg = dataclasses.replace(base_cfg.model, action_horizon=50)  # base chunk_size=50

with torch.device("meta"):
    meta_model = PI0Pytorch(config=mcfg)
expected = {k: tuple(v.shape) for k, v in meta_model.state_dict().items()}
del meta_model

with safetensors.safe_open(os.path.join(src, "model.safetensors"), framework="pt") as f:
    lerobot = {k: tuple(f.get_slice(k).get_shape()) for k in f.keys()}
stripped = {(k[len("model."):] if k.startswith("model.") else k): v for k, v in lerobot.items()}  # base 镜像无前缀，droid 镜像有
missing = sorted(set(expected) - set(stripped))
extra = sorted(set(stripped) - set(expected))
mismatch = {k: (expected[k], stripped[k]) for k in set(expected) & set(stripped) if expected[k] != stripped[k]}
print(f"expected {len(expected)}, lerobot {len(stripped)}, missing {len(missing)}, extra {len(extra)}, mismatch {len(mismatch)}")
if missing: print("missing:", missing[:10])
if extra: print("extra:", extra[:10])
if mismatch: print("mismatch:", dict(list(mismatch.items())[:10]))
if mismatch or extra: sys.exit("FATAL: incompatible")

sd = {}
with safetensors.safe_open(os.path.join(src, "model.safetensors"), framework="pt") as f:
    for k in f.keys():
        sd[(k[len("model."):] if k.startswith("model.") else k)] = f.get_tensor(k).to(torch.bfloat16)
model = PI0Pytorch(config=mcfg)
ma, ua = model.load_state_dict(sd, strict=False)
print("missing_after:", list(ma), "unexpected_after:", list(ua))
if ua: sys.exit("FATAL: unexpected keys")
params = dict(model.named_parameters())
for k in ma:
    if k.endswith("embed_tokens.weight") and any(p.endswith("lm_head.weight") for p in params):
        continue  # tied pair, restore below
    if not (k.endswith("lm_head.weight") and any(p.endswith("embed_tokens.weight") for p in params)):
        sys.exit(f"FATAL: non-tied missing {k}")
# restore tied embeddings (base mirror saved via save_model, dropped the tied duplicate)
model.paligemma_with_expert.paligemma.tie_weights()
missing2 = [k for k in expected if k not in model.state_dict()]
if missing2: sys.exit(f"FATAL: still missing after tie_weights: {missing2}")
del sd
os.makedirs(dst, exist_ok=True)
safetensors.torch.save_model(model, os.path.join(dst, "model.safetensors"))
os.makedirs(os.path.join(dst, "assets", "droid"), exist_ok=True)
shutil.copy(os.path.join(assets, "droid", "norm_stats.json"), os.path.join(dst, "assets", "droid", "norm_stats.json"))
json.dump({"action_dim": mcfg.action_dim, "action_horizon": 50,
           "paligemma_variant": mcfg.paligemma_variant, "action_expert_variant": mcfg.action_expert_variant,
           "precision": "bfloat16"}, open(os.path.join(dst, "config.json"), "w"), indent=2)
json.dump({"source": "https://huggingface.co/lerobot/pi05_base",
           "source_sha256": "0eb11ca9587678c1d2ef8cf32807c29f8ce53a2bfdfc1aa4a4c96f16fca59b0f",
           "openpi_commit": "215abfb217dbac7d5f1273282331b9b1866c0479",
           "config": "pi05_droid transforms + action_horizon=50 (base chunk_size)",
           "norm_stats": "gs://openpi-assets/checkpoints/pi05_base/assets/droid/norm_stats.json",
           "norm_stats_sha256": "508e75bb8f28f86ad8998a2254d2076fdd42caf26d8a89baecd5de0f628e2280",
           "converted_at": datetime.datetime.now().isoformat()},
          open(os.path.join(dst, "CONVERSION.json"), "w"), indent=2)
print("saved:", dst)
PY
echo "== DONE =="
du -sh "$DST"
