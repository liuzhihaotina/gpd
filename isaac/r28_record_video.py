#!/usr/bin/env python3
"""云侧：录仿真 rollout 帧序列（第三人称相机），供本地合成 GIF/MP4。

用法：uv run isaaclab -p .../28_record_video.py --cfg reach --checkpoint <pt> \
        --usd <color.usdc> --frames 90 --outdir /root/autodl-tmp/isaac/frames_reach
"""
import argparse
import math
import os
import sys

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
parser.add_argument("--cfg", default="reach", choices=["reach", "lift"])
parser.add_argument("--checkpoint", default="")
parser.add_argument("--usd", default="/root/autodl-tmp/isaac/armpi_ultra_color.usdc")
parser.add_argument("--frames", type=int, default=90)
parser.add_argument("--outdir", default="/root/autodl-tmp/isaac/frames_reach")
parser.add_argument("--num_envs", type=int, default=4)
parser.add_argument("--no-textures", action="store_true")
parser.add_argument("--std-type", default="scalar", choices=["scalar", "log"])
add_launcher_args(parser)
args_cli = parser.parse_args()

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
if args_cli.cfg == "reach":
    from reach_env_cfg import ReachEnvCfg as BaseCfg, ReachSceneCfg as BaseScene
else:
    from lift_env_cfg import LiftEnvCfg as BaseCfg, LiftSceneCfg as BaseScene

import torch
import isaaclab.sim as sim_utils
from isaaclab.assets import AssetBaseCfg
from isaaclab.envs import ManagerBasedRLEnv
from isaaclab.sensors import CameraCfg
from isaaclab.utils import configclass
from isaaclab_newton.renderers import NewtonWarpRendererCfg
from isaaclab_rl.rsl_rl import RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg, RslRlMLPModelCfg, RslRlVecEnvWrapper
from isaaclab_rl.rsl_rl.utils import check_rsl_rl_version, create_rsl_rl_runner, handle_deprecated_rsl_rl_cfg


def lookat_quat(pos, target, up=(0.0, 0.0, 1.0)):
    import numpy as np
    f = np.array(target, float) - np.array(pos, float)
    f /= np.linalg.norm(f)
    y = np.cross(np.array(up, float), f); y /= np.linalg.norm(y)
    z = np.cross(f, y)
    R = np.stack([f, y, z], axis=1)
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w = 0.25 * s; x = (R[2, 1] - R[1, 2]) / s
        yq = (R[0, 2] - R[2, 0]) / s; zq = (R[1, 0] - R[0, 1]) / s
    else:
        i = int(np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
        if i == 0:
            s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
            w = (R[2, 1] - R[1, 2]) / s; x = 0.25 * s
            yq = (R[0, 1] + R[1, 0]) / s; zq = (R[0, 2] + R[2, 0]) / s
        elif i == 1:
            s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
            w = (R[0, 2] - R[2, 0]) / s; x = (R[0, 1] + R[1, 0]) / s
            yq = 0.25 * s; zq = (R[1, 2] + R[2, 1]) / s
        else:
            s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
            w = (R[1, 0] - R[0, 1]) / s; x = (R[0, 2] + R[2, 0]) / s
            yq = (R[1, 2] + R[2, 1]) / s; zq = 0.25 * s
    return (x, yq, zq, w)


POS = (0.75, -0.75, 0.55)
TGT = (0.15, 0.0, 0.18)


@configclass
class VideoSceneCfg(BaseScene):
    camera: CameraCfg = CameraCfg(
        prim_path="{ENV_REGEX_NS}/Camera",
        offset=CameraCfg.OffsetCfg(pos=POS, rot=lookat_quat(POS, TGT), convention="world"),
        spawn=sim_utils.PinholeCameraCfg(focal_length=24.0, focus_distance=400.0,
                                        horizontal_aperture=20.955, clipping_range=(0.05, 20.0)),
        width=640, height=480, data_types=["rgb"],
        renderer_cfg=NewtonWarpRendererCfg(enable_textures=not args_cli.no_textures), update_period=0.0,
    )


@configclass
class VideoEnvCfg(BaseCfg):
    scene: VideoSceneCfg = VideoSceneCfg(num_envs=4, env_spacing=0.6, replicate_physics=True)


with launch_simulation(VideoEnvCfg().sim, args_cli):
    cfg = VideoEnvCfg()
    cfg.scene.num_envs = args_cli.num_envs
    cfg.scene.robot.spawn.usd_path = args_cli.usd
    env = ManagerBasedRLEnv(cfg)
    cam = env.scene["camera"]
    os.makedirs(args_cli.outdir, exist_ok=True)

    @configclass
    class AgentCfg(RslRlOnPolicyRunnerCfg):
        num_steps_per_env = 24
        experiment_name = "armpi_video"
        actor = RslRlMLPModelCfg(hidden_dims=[256, 128, 64], activation="elu",
                                 distribution_cfg=RslRlMLPModelCfg.GaussianDistributionCfg(init_std=0.5, std_type=args_cli.std_type))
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
    for i in range(args_cli.frames):
        obs, rew, dones, info = wrapped.step(policy(obs).detach())
        cam.update(env.sim.cfg.dt)
        rgb = cam.data.output["rgb"][0, ..., :3].cpu().numpy().astype("uint8")
        Image.fromarray(rgb).save(os.path.join(args_cli.outdir, f"f{i:03d}.png"))
    print("FRAMES_SAVED:", args_cli.outdir, args_cli.frames)
    env.close()
