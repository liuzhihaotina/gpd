#!/usr/bin/env bash
# 06_convert_lerobot_to_openpi.sh — lerobot/pi05_droid(fp32, model.前缀) → openpi PI0Pytorch 格式(bf16)
# 前置: 04 env 就绪 + 05 下载完成。键集/形状先校验，不匹配即中止（退回 GCS JAX 转换路线）。
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p log
LOG="log/06_convert_$(date +%Y%m%d_%H%M%S).log"
exec > >(tee "$LOG") 2>&1
source .venv/bin/activate

SRC=/home/dir/models/lerobot_pi05_droid
DST=/home/dir/models/pi05_droid_pytorch
ASSETS=/home/dir/models/openpi_assets

python - "$SRC" "$DST" "$ASSETS" <<'PY'
import json, os, sys, datetime, shutil
import torch, safetensors, safetensors.torch
from openpi.training import config as _config
from openpi.models_pytorch.pi0_pytorch import PI0Pytorch

src, dst, assets = sys.argv[1], sys.argv[2], sys.argv[3]
cfg = _config.get_config("pi05_droid")

# 1) expected keys/shapes from meta model
with torch.device("meta"):
    meta_model = PI0Pytorch(config=cfg.model)
expected = {k: tuple(v.shape) for k, v in meta_model.state_dict().items()}
del meta_model

# 2) lerobot header
with safetensors.safe_open(os.path.join(src, "model.safetensors"), framework="pt") as f:
    lerobot = {k: tuple(f.get_slice(k).get_shape()) for k in f.keys()}
stripped = {k[len("model."):]: v for k, v in lerobot.items() if k.startswith("model.")}
assert len(stripped) == len(lerobot), "unexpected key without model. prefix"

missing = sorted(set(expected) - set(stripped))
extra = sorted(set(stripped) - set(expected))
mismatch = {k: (expected[k], stripped[k]) for k in set(expected) & set(stripped) if expected[k] != stripped[k]}
print(f"expected {len(expected)}, lerobot {len(stripped)}, missing {len(missing)}, extra {len(extra)}, shape-mismatch {len(mismatch)}")
# tied weights may legitimately be absent from either side; report first, decide below
if missing: print("missing:", missing[:10])
if extra: print("extra:", extra[:10])
if mismatch: print("mismatch:", dict(list(mismatch.items())[:10]))
if mismatch or extra:
    sys.exit("FATAL: key/shape incompatible, fallback to GCS JAX conversion")

# 3) stream convert to bf16
sd = {}
with safetensors.safe_open(os.path.join(src, "model.safetensors"), framework="pt") as f:
    for k in f.keys():
        t = f.get_tensor(k)
        sd[k[len("model."):]] = t.to(torch.bfloat16)
        del t
model = PI0Pytorch(config=cfg.model)
missing_after, unexpected_after = model.load_state_dict(sd, strict=False)
print("load_state_dict missing:", list(missing_after), "unexpected:", list(unexpected_after))
if unexpected_after: sys.exit("FATAL: unexpected keys after load")
# missing must be tied weights only: verify each missing key is tied to a present param
tied_ok = True
params = dict(model.named_parameters())
for k in missing_after:
    # find a present param sharing storage with the missing one (tied)
    base = k.rsplit(".", 1)[0]
    if not any(torch.equal(params[k], params[p]) for p in params if p != k and p.rsplit(".",1)[0] == base):
        # lm_head tied to embed_tokens is the known case; accept only that pattern
        if not (k.endswith("lm_head.weight") and any(p.endswith("embed_tokens.weight") for p in params)):
            tied_ok = False; print("non-tied missing:", k)
if not tied_ok: sys.exit("FATAL: non-tied missing keys")
del sd

# 4) save canonical openpi format (save_model handles tied weights)
os.makedirs(dst, exist_ok=True)
safetensors.torch.save_model(model, os.path.join(dst, "model.safetensors"))
os.makedirs(os.path.join(dst, "assets", "droid"), exist_ok=True)
shutil.copy(os.path.join(assets, "droid", "norm_stats.json"), os.path.join(dst, "assets", "droid", "norm_stats.json"))
mc = cfg.model
json.dump({"action_dim": mc.action_dim, "action_horizon": mc.action_horizon,
           "paligemma_variant": mc.paligemma_variant, "action_expert_variant": mc.action_expert_variant,
           "precision": "bfloat16"}, open(os.path.join(dst, "config.json"), "w"), indent=2)
json.dump({"source": "https://huggingface.co/lerobot/pi05_droid",
           "source_sha256": "684c8b2033dcfacee9c6a83f38810ecc77df2c81aeb171bb87319da01fafcfaa",
           "openpi_commit": "215abfb217dbac7d5f1273282331b9b1866c0479",
           "config": "pi05_droid", "dtype": "bfloat16",
           "norm_stats": "gs://openpi-assets/checkpoints/pi05_droid/assets/droid/norm_stats.json",
           "converted_at": datetime.datetime.now().isoformat(),
           "note": "strip model. prefix, fp32->bf16; key/shape verified against PI0Pytorch meta model"},
          open(os.path.join(dst, "CONVERSION.json"), "w"), indent=2)
print("saved:", dst)
PY
echo "== DONE =="
du -sh "$DST"
