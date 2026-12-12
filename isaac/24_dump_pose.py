#!/usr/bin/env python3
"""云侧：dump Reach 策略 rollout 的 body 位姿序列（供本地画骨架动图）。

用法：uv run --frozen isaaclab -p .../24_dump_pose.py --checkpoint <pt> --out /root/autodl-tmp/isaac_smoke/pose.npz
"""
import argparse
import os
import sys

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
parser.add_argument("--checkpoint", default="")
parser.add_argument("--out", default="/root/autodl-tmp/isaac_smoke/pose.npz")
parser.add_argument("--steps", type=int, default=120)
add_launcher_args(parser)
args_cli = parser.parse_args()

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from reach_env_cfg import ReachEnvCfg

import numpy as np
import torch
from isaaclab.envs import ManagerBasedRLEnv
from isaaclab_rl.rsl_rl import RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg, RslRlMLPModelCfg, RslRlVecEnvWrapper
from isaaclab_rl.rsl_rl.utils import check_rsl_rl_version, create_rsl_rl_runner, handle_deprecated_rsl_rl_cfg
from isaaclab.utils import configclass

with launch_simulation(ReachEnvCfg().sim, args_cli):
    cfg = ReachEnvCfg()
    cfg.scene.num_envs = 1
    env = ManagerBasedRLEnv(cfg)
    robot = env.scene["robot"]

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

    bodies, targets = [], []
    for i in range(args_cli.steps):
        obs, rew, dones, info = wrapped.step(policy(obs).detach())
        bodies.append(robot.data.body_pos_w.torch[0].cpu().numpy().copy())
        targets.append(env.command_manager.get_command("ee_pose")[0, :3].cpu().numpy().copy())
    np.savez(args_cli.out, bodies=np.array(bodies), targets=np.array(targets),
             body_names=np.array(robot.body_names))
    print("POSE_SAVED:", args_cli.out, np.array(bodies).shape)
    env.close()
