#!/usr/bin/env python3
"""云侧 R5：Lift 下降过程 overlay 录像（品红=碰撞体 / 蓝黑=视觉），ext+wrist 双机位。

用法：uv run isaaclab -p .../r36_overlay_descent.py --checkpoint <lift pt> --frames 150
"""
import argparse
import math
import os
import sys

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
parser.add_argument("--checkpoint", required=True)
parser.add_argument("--usd", default="/root/autodl-tmp/isaac_smoke/assets/armpi_ultra_overlay.usdc")
parser.add_argument("--frames", type=int, default=150)
parser.add_argument("--outdir", default="/root/autodl-tmp/isaac_smoke/frames_overlay")
parser.add_argument("--std-type", default="log")
add_launcher_args(parser)
args_cli = parser.parse_args()

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lift_env_cfg import LiftEnvCfg, LiftSceneCfg

import torch
import isaaclab.sim as sim_utils
from isaaclab.envs import ManagerBasedRLEnv
from isaaclab.sensors import CameraCfg
from isaaclab.utils import configclass
from isaaclab_newton.renderers import NewtonWarpRendererCfg
from isaaclab_rl.rsl_rl import RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg, RslRlMLPModelCfg, RslRlVecEnvWrapper
from isaaclab_rl.rsl_rl.utils import check_rsl_rl_version, create_rsl_rl_runner, handle_deprecated_rsl_rl_cfg


def lookat(pos, tgt, up=(0.0, 0.0, 1.0)):
    import numpy as np
    f = np.array(tgt, float) - np.array(pos, float); f /= np.linalg.norm(f)
    y = np.cross(np.array(up, float), f); y /= np.linalg.norm(y)
    z = np.cross(f, y); Rm = np.stack([f, y, z], axis=1)
    tr = Rm[0, 0] + Rm[1, 1] + Rm[2, 2]; s = math.sqrt(tr + 1.0) * 2
    return ((Rm[2, 1] - Rm[1, 2]) / s, (Rm[0, 2] - Rm[2, 0]) / s,
            (Rm[1, 0] - Rm[0, 1]) / s, 0.25 * s)


@configclass
class OverlayScene(LiftSceneCfg):
    ext_cam: CameraCfg = CameraCfg(
        prim_path="{ENV_REGEX_NS}/ExtCam",
        offset=CameraCfg.OffsetCfg(pos=(0.28, -0.34, 0.13),
                                   rot=lookat((0.28, -0.34, 0.13), (0.06, -0.02, 0.10)),
                                   convention="world"),
        spawn=sim_utils.PinholeCameraCfg(focal_length=15.1, focus_distance=400.0,
                                        horizontal_aperture=20.955, clipping_range=(0.05, 20.0)),
        width=848, height=480, data_types=["rgb"],
        renderer_cfg=NewtonWarpRendererCfg(), update_period=0.0)
    wrist_cam: CameraCfg = CameraCfg(
        prim_path="{ENV_REGEX_NS}/Robot/Geometry/base_link/link1/link2/link3/link4/camera_connet_link/WristCam",
        offset=CameraCfg.OffsetCfg(pos=(0.0, 0.0, 0.04),
                                   rot=lookat((0.0, 0.0, 0.04), (0.12, 0.0, -0.10)),
                                   convention="world"),
        spawn=sim_utils.PinholeCameraCfg(focal_length=15.1, focus_distance=400.0,
                                        horizontal_aperture=20.955, clipping_range=(0.02, 10.0)),
        width=640, height=400, data_types=["rgb"],
        renderer_cfg=NewtonWarpRendererCfg(), update_period=0.0)


@configclass
class OverlayEnvCfg(LiftEnvCfg):
    scene: OverlayScene = OverlayScene(num_envs=4, env_spacing=0.6, replicate_physics=True)


with launch_simulation(OverlayEnvCfg().sim, args_cli):
    cfg = OverlayEnvCfg()
    cfg.scene.num_envs = 4
    cfg.scene.robot.spawn.usd_path = args_cli.usd
    env = ManagerBasedRLEnv(cfg)
    ce, cw = env.scene["ext_cam"], env.scene["wrist_cam"]

    @configclass
    class AgentCfg(RslRlOnPolicyRunnerCfg):
        num_steps_per_env = 24
        experiment_name = "overlay"
        actor = RslRlMLPModelCfg(hidden_dims=[256, 128, 64], activation="elu",
                                 distribution_cfg=RslRlMLPModelCfg.GaussianDistributionCfg(
                                     init_std=0.5, std_type=args_cli.std_type))
        critic = RslRlMLPModelCfg(hidden_dims=[256, 128, 64], activation="elu")
        algorithm = RslRlPpoAlgorithmCfg(num_learning_epochs=5, num_mini_batches=4,
                                         learning_rate=1e-3, schedule="adaptive", gamma=0.99,
                                         lam=0.95, entropy_coef=0.005, desired_kl=0.01,
                                         max_grad_norm=1.0, value_loss_coef=1.0,
                                         use_clipped_value_loss=True, clip_param=0.2)

    wrapped = RslRlVecEnvWrapper(env)
    runner = create_rsl_rl_runner(wrapped, handle_deprecated_rsl_rl_cfg(AgentCfg(), check_rsl_rl_version()), log_dir=None)
    runner.load(args_cli.checkpoint)
    policy = runner.get_inference_policy(device=env.device)
    obs = wrapped.get_observations()
    from PIL import Image
    for name in ("ext", "wrist"):
        os.makedirs(os.path.join(args_cli.outdir, name), exist_ok=True)
    for i in range(args_cli.frames):
        obs, _, _, _ = wrapped.step(policy(obs).detach())
        ce.update(env.sim.cfg.dt); cw.update(env.sim.cfg.dt)
        for name, c in (("ext", ce), ("wrist", cw)):
            fr = c.data.output["rgb"][0, ..., :3].cpu().numpy().astype("uint8")
            Image.fromarray(fr).save(os.path.join(args_cli.outdir, name, f"f{i:03d}.png"))
    print("OVERLAY_FRAMES_SAVED:", args_cli.outdir, args_cli.frames)
    env.close()
