#!/usr/bin/env python3
"""判别实验：官方 cartpole 相机环境渲染一帧存 PNG（Warp 渲染器，无 Vulkan）。"""
import argparse

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
parser.add_argument("--out", default="/root/autodl-tmp/isaac/cartpole_snap.png")
add_launcher_args(parser)
args_cli = parser.parse_args()

import torch
from isaaclab.envs import ManagerBasedRLEnv
from isaaclab_tasks.core.cartpole.cartpole_manager_camera_env_cfg import CartpoleCameraEnvCfg
from isaaclab_newton.physics import NewtonCfg

cfg = CartpoleCameraEnvCfg().default
cfg.scene.num_envs = 4
cfg.sim.physics = NewtonCfg()
from isaaclab_newton.renderers import NewtonWarpRendererCfg
from isaaclab_tasks.core.cartpole.cartpole_common import CartpoleTiledCameraCfg
_cam = CartpoleTiledCameraCfg().default
_cam.renderer_cfg = NewtonWarpRendererCfg()
cfg.scene.tiled_camera = _cam

with launch_simulation(cfg.sim, args_cli):
    env = ManagerBasedRLEnv(cfg)
    env.reset()
    for i in range(30):
        env.step(torch.zeros(4, env.action_manager.total_action_dim, device=env.device))
    cam = env.scene["tiled_camera"]
    rgb = cam.data.output["rgb"][0, ..., :3].cpu().numpy().astype("uint8")
    from PIL import Image
    Image.fromarray(rgb).save(args_cli.out)
    print("CARTPOLE_SAVED:", args_cli.out, rgb.shape)
    env.close()
