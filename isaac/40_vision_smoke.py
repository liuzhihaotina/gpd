#!/usr/bin/env python3
"""视觉 env 骨架冒烟：观测链路三槽出图 + 形状/值域检查 + 存 PNG 供人工查。

用法（云上 IsaacLab 目录）：
  uv run --frozen isaaclab -p .../40_vision_smoke.py --num_envs 16 \
      --usd .../usd_fix2/armpi_ultra_fix/armpi_ultra_fix.usda
"""
import argparse
import sys
from pathlib import Path

import torch

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
parser.add_argument("--num_envs", type=int, default=16)
parser.add_argument("--steps", type=int, default=30)
parser.add_argument("--usd", default=None)
parser.add_argument("--out", default="/root/autodl-tmp/isaac_smoke/vision_smoke")
add_launcher_args(parser)
args_cli = parser.parse_args()

sys.path.insert(0, str(Path(__file__).resolve().parent))
from vision_env_cfg import VisionEnvCfg, CAM

from isaaclab.envs import ManagerBasedRLEnv

with launch_simulation(VisionEnvCfg().sim, args_cli):
    cfg = VisionEnvCfg()
    cfg.scene.num_envs = args_cli.num_envs
    if args_cli.usd:
        cfg.scene.robot.spawn.usd_path = args_cli.usd
    env = ManagerBasedRLEnv(cfg)
    obs, _ = env.reset()
    for k, v in obs.items():
        if isinstance(v, dict):
            for kk, vv in v.items():
                print("obs", k + "." + kk, tuple(vv.shape), "range", float(vv.min()), float(vv.max()))
        else:
            print("obs", k, tuple(v.shape), "range", float(v.min()), float(v.max()))
    for t in range(args_cli.steps):
        act = torch.rand(env.num_envs, env.action_manager.total_action_dim, device=env.device) * 2 - 1
        obs, rew, term, trunc, info = env.step(act)
    print("reward mean", float(rew.mean()))
    out = Path(args_cli.out)
    out.mkdir(parents=True, exist_ok=True)
    import numpy as np
    from PIL import Image
    for key, cam_key in [("wrist", "wrist"), ("ext", "external_d435i")]:
        v = obs[key]["rgb"] if isinstance(obs[key], dict) else obs[key]
        a = v[0].cpu().numpy()
        h, w = CAM[cam_key]["resolution"][1], CAM[cam_key]["resolution"][0]
        a = a.reshape(h, w, -1)[..., :3]
        a = (a * 255).astype(np.uint8) if a.max() <= 1.0 else a.astype(np.uint8)
        Image.fromarray(a).save(out / f"{key}_rgb.png")
        print("saved", key, a.shape)
    d = obs["depth"]["encoded"] if isinstance(obs["depth"], dict) else obs["depth"]
    a = (d[0].cpu().numpy() * 255).astype(np.uint8)
    Image.fromarray(a).save(out / "depth_encoded.png")
    print("saved depth", a.shape, "valid_frac", float((a[..., 2] > 0).mean()))
    print("VISION_SMOKE_OK")
    env.close()
