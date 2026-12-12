#!/usr/bin/env python3
"""阶段 1（云侧）：Reach 训练快照——无头渲染一帧第三人称图像。

用法（云上 IsaacLab 目录）：
  uv run --frozen isaaclab -p .../23_snapshot.py --checkpoint <model_xxx.pt> --out /root/autodl-tmp/isaac_smoke/snapshot.png
"""
import argparse
import math
import os
import sys

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
parser.add_argument("--checkpoint", default="")
parser.add_argument("--out", default="/root/autodl-tmp/isaac_smoke/snapshot.png")
parser.add_argument("--num_envs", type=int, default=4)
parser.add_argument("--usd", default="", help="覆盖资产路径（如去 instance 版）")
parser.add_argument("--renderer", default="newton", choices=["newton", "ovrtx"])
parser.add_argument("--keep-ground", action="store_true")
parser.add_argument("--debug-cube", action="store_true")
parser.add_argument("--steps", type=int, default=60)
add_launcher_args(parser)
args_cli = parser.parse_args()

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from reach_env_cfg import ReachEnvCfg, ReachSceneCfg
from isaaclab.assets import AssetBaseCfg

import torch
import isaaclab.sim as sim_utils
from isaaclab.envs import ManagerBasedRLEnv
from isaaclab.sensors import CameraCfg
from isaaclab.utils import configclass
from isaaclab_newton.renderers import NewtonWarpRendererCfg
from isaaclab_ov.renderers import OVRTXRendererCfg
from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
from isaaclab_rl.rsl_rl.utils import (
    check_rsl_rl_version,
    create_rsl_rl_runner,
    handle_deprecated_rsl_rl_cfg,
)


@configclass
class SnapshotSceneCfg(ReachSceneCfg):
    cube: AssetBaseCfg = AssetBaseCfg(
        prim_path="/World/Cube",
        spawn=sim_utils.CuboidCfg(
            size=(0.15, 0.15, 0.15),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(1.0, 0.0, 0.0)),
        ),
        init_state=AssetBaseCfg.InitialStateCfg(pos=(0.0, 0.0, 0.3 if args_cli.debug_cube else -5.0)),
    )
    camera: CameraCfg = CameraCfg(
        prim_path="{ENV_REGEX_NS}/Camera",
        offset=CameraCfg.OffsetCfg(
            pos=(0.45, 0.0, 1.6),
            rot=(0.0, 0.0, 0.0, 1.0),
            convention="world",
        ),
        spawn=sim_utils.PinholeCameraCfg(
            focal_length=24.0, focus_distance=400.0, horizontal_aperture=20.955,
            clipping_range=(0.05, 20.0),
        ),
        width=960, height=540,
        data_types=["rgb"],
        renderer_cfg=OVRTXRendererCfg() if args_cli.renderer == "ovrtx" else NewtonWarpRendererCfg(),
        update_period=0.0,
    )


@configclass
class SnapshotEnvCfg(ReachEnvCfg):
    scene: SnapshotSceneCfg = SnapshotSceneCfg(num_envs=4, env_spacing=0.6, replicate_physics=True)


with launch_simulation(SnapshotEnvCfg().sim, args_cli):
    cfg = SnapshotEnvCfg()
    cfg.scene.num_envs = args_cli.num_envs
    if not args_cli.keep_ground:
        cfg.scene.ground = None  # 官方相机任务同款：地面会遮挡 Warp 渲染
    if args_cli.usd:
        cfg.scene.robot.spawn.usd_path = args_cli.usd
    env = ManagerBasedRLEnv(cfg)
    cam = env.scene["camera"]

    if args_cli.checkpoint:
        from isaaclab_rl.rsl_rl import RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg, RslRlMLPModelCfg

        @configclass
        class AgentCfg(RslRlOnPolicyRunnerCfg):
            num_steps_per_env = 24
            experiment_name = "armpi_reach"
            actor = RslRlMLPModelCfg(
                hidden_dims=[256, 128, 64], activation="elu",
                distribution_cfg=RslRlMLPModelCfg.GaussianDistributionCfg(init_std=0.5),
            )
            critic = RslRlMLPModelCfg(hidden_dims=[256, 128, 64], activation="elu")
            algorithm = RslRlPpoAlgorithmCfg(
                num_learning_epochs=5, num_mini_batches=4, learning_rate=1.0e-3,
                schedule="adaptive", gamma=0.99, lam=0.95, entropy_coef=0.005,
                desired_kl=0.01, max_grad_norm=1.0, value_loss_coef=1.0,
                use_clipped_value_loss=True, clip_param=0.2,
            )

        wrapped = RslRlVecEnvWrapper(env)
        runner = create_rsl_rl_runner(wrapped, handle_deprecated_rsl_rl_cfg(AgentCfg(), check_rsl_rl_version()), log_dir=None)
        runner.load(args_cli.checkpoint)
        policy = runner.get_inference_policy(device=env.device)
        obs = wrapped.get_observations()
        step_fn = lambda: wrapped.step(policy(obs).detach())
    else:
        obs, _ = env.reset()
        step_fn = lambda: env.step(torch.rand(env.num_envs, env.action_manager.total_action_dim, device=env.device) * 2 - 1)

    for i in range(args_cli.steps):
        out = step_fn()
        obs = out[0]
        cam.update(env.sim.cfg.dt)

    rgb = cam.data.output["rgb"][0, ..., :3].cpu().numpy().astype("uint8")
    from PIL import Image
    Image.fromarray(rgb).save(args_cli.out)
    print("SNAPSHOT_SAVED:", args_cli.out, rgb.shape)
    env.close()
