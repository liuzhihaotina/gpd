#!/usr/bin/env python3
"""阶段 2（云侧）：Lift 训练 / 冒烟。用法同 21_train_reach.py。"""
import argparse
import os
import sys
import time
from datetime import datetime

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
parser.add_argument("--num_envs", type=int, default=4096)
parser.add_argument("--max_iterations", type=int, default=3000)
parser.add_argument("--smoke", action="store_true")
parser.add_argument("--seed", type=int, default=42)
add_launcher_args(parser)
args_cli = parser.parse_args()

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lift_env_cfg import LiftEnvCfg

import torch
from isaaclab.envs import ManagerBasedRLEnv
from isaaclab_rl.rsl_rl import (
    RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg, RslRlMLPModelCfg, RslRlVecEnvWrapper,
)
from isaaclab_rl.rsl_rl.utils import (
    check_rsl_rl_version, create_rsl_rl_runner, handle_deprecated_rsl_rl_cfg,
)
from isaaclab.utils import configclass

with launch_simulation(LiftEnvCfg().sim, args_cli):
    cfg = LiftEnvCfg()
    cfg.scene.num_envs = args_cli.num_envs
    cfg.seed = args_cli.seed
    env = ManagerBasedRLEnv(cfg)

    if args_cli.smoke:
        obs, _ = env.reset()
        print("obs dim:", obs["policy"].shape, "action dim:", env.action_manager.total_action_dim)
        for i in range(60):
            act = torch.rand(env.num_envs, env.action_manager.total_action_dim, device=env.device) * 2 - 1
            obs, rew, term, trunc, info = env.step(act)
        cube_z = env.scene["cube"].data.root_pos_w.torch[:, 2]
        print(f"smoke reward mean={rew.mean().item():.4f} cube_z mean={cube_z.mean().item():.4f}")
        print("obs finite:", bool(torch.isfinite(obs["policy"]).all()))
        print("SMOKE_OK")
        env.close()
        sys.exit(0)

    @configclass
    class AgentCfg(RslRlOnPolicyRunnerCfg):
        num_steps_per_env = 24
        max_iterations = args_cli.max_iterations
        save_interval = 200
        experiment_name = "armpi_lift"
        run_name = f"n{args_cli.num_envs}_seed{args_cli.seed}"
        logger = "tensorboard"
        seed = args_cli.seed
        actor = RslRlMLPModelCfg(
            hidden_dims=[256, 128, 64], activation="elu",
            distribution_cfg=RslRlMLPModelCfg.GaussianDistributionCfg(init_std=0.5, std_type="log"),
        )
        critic = RslRlMLPModelCfg(hidden_dims=[256, 128, 64], activation="elu")
        algorithm = RslRlPpoAlgorithmCfg(
            num_learning_epochs=5, num_mini_batches=4, learning_rate=1.0e-3,
            schedule="adaptive", gamma=0.99, lam=0.95, entropy_coef=0.005,
            desired_kl=0.01, max_grad_norm=1.0, value_loss_coef=1.0,
            use_clipped_value_loss=True, clip_param=0.2,
        )

    agent_cfg = handle_deprecated_rsl_rl_cfg(AgentCfg(), check_rsl_rl_version())
    log_dir = os.path.join("/root/autodl-tmp/isaac/runs/lift",
                           datetime.now().strftime("%Y%m%d_%H%M%S") + f"_{agent_cfg.run_name}")
    os.makedirs(log_dir, exist_ok=True)
    env = RslRlVecEnvWrapper(env)
    runner = create_rsl_rl_runner(env, agent_cfg, log_dir=log_dir)
    t0 = time.time()
    runner.learn(num_learning_iterations=args_cli.max_iterations, init_at_random_ep_len=True)
    print(f"TRAIN_DONE wall={time.time()-t0:.1f}s log_dir={log_dir}")
    env.close()
