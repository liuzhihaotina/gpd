#!/usr/bin/env python3
"""阶段 1（云侧）：Reach 策略评估——成功率 + 误差分位。

用法（云上 IsaacLab 目录）：
  uv run --frozen isaaclab -p .../22_eval_reach.py --num_envs 1024 --episodes 3 \
      --run /root/autodl-tmp/isaac_smoke/runs/reach/20261212_171603_n4096_seed42

判据：每集最后 30 步 EE-目标平均距离 < 0.02 m 记成功。
"""
import argparse
import glob
import os
import sys

import torch

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
parser.add_argument("--num_envs", type=int, default=1024)
parser.add_argument("--episodes", type=int, default=3)
parser.add_argument("--run", default="/root/autodl-tmp/isaac_smoke/runs/reach/20261212_171603_n4096_seed42")
parser.add_argument("--success_thresh", type=float, default=0.02)
add_launcher_args(parser)
args_cli = parser.parse_args()

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from reach_env_cfg import ReachEnvCfg, EE_BODY

from isaaclab.envs import ManagerBasedRLEnv
from isaaclab_rl.rsl_rl import RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg, RslRlMLPModelCfg, RslRlVecEnvWrapper
from isaaclab_rl.rsl_rl.utils import check_rsl_rl_version, create_rsl_rl_runner, handle_deprecated_rsl_rl_cfg
from isaaclab.utils import configclass
from isaaclab.utils.math import combine_frame_transforms

with launch_simulation(ReachEnvCfg().sim, args_cli):
    cfg = ReachEnvCfg()
    cfg.scene.num_envs = args_cli.num_envs
    cfg.seed = 123
    # 评估：每集单一目标（不重采样），避免尾段撞上跳变瞬态
    cfg.commands.ee_pose.resampling_time_range = (1000.0, 1000.0)
    env = ManagerBasedRLEnv(cfg)
    robot = env.scene["robot"]
    ee_idx = robot.find_bodies(EE_BODY)[0][0]

    @configclass
    class AgentCfg(RslRlOnPolicyRunnerCfg):
        num_steps_per_env = 24
        max_iterations = 1500
        save_interval = 100
        experiment_name = "armpi_reach"
        logger = "tensorboard"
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

    agent_cfg = handle_deprecated_rsl_rl_cfg(AgentCfg(), check_rsl_rl_version())
    venv = RslRlVecEnvWrapper(env)
    runner = create_rsl_rl_runner(venv, agent_cfg, log_dir=None)
    ckpts = sorted(glob.glob(os.path.join(args_cli.run, "model_*.pt")),
                   key=lambda p: int(p.split("_")[-1].split(".")[0]))
    runner.load(ckpts[-1])
    print("loaded:", ckpts[-1])
    policy = runner.get_inference_policy(device=env.device)

    steps_per_ep = int(cfg.episode_length_s * 30)  # 30Hz
    tail = 30
    succ, errs = [], []
    obs, _ = venv.reset()
    act = torch.zeros(env.num_envs, env.action_manager.total_action_dim, device=env.device)
    for ep in range(args_cli.episodes):
        err_buf = []
        for t in range(steps_per_ep):
            cmd = env.command_manager.get_command("ee_pose")[:, :3]
            des_w, _ = combine_frame_transforms(robot.data.root_pos_w.torch, robot.data.root_quat_w.torch, cmd)
            err = (robot.data.body_pos_w.torch[:, ee_idx] - des_w).norm(dim=-1)
            err_buf.append(err)
            if t in (0, 30, 60, 120, 180, 239):
                jp = robot.data.joint_pos.torch
                print(f"t={t} err_mean={err.mean().item():.4f} act_absmean={act.abs().mean().item():.4f} "
                      f"joint_absmean={jp.abs().mean().item():.4f}")
            with torch.no_grad():
                act = policy(obs)
            obs, rew, done, info = venv.step(act)
            if done.any():
                d = done.bool()
                m = torch.stack(err_buf[-tail:]).mean(0)
                succ.append((m[d] < args_cli.success_thresh).float().mean().item())
                errs.append(m[d].mean().item())
                err_buf = []
        if err_buf:
            m = torch.stack(err_buf[-tail:]).mean(0)
            succ.append((m < args_cli.success_thresh).float().mean().item())
            errs.append(m.mean().item())
    succ = [s for s in succ if s is not None]
    errs = [e for e in errs if e is not None]
    print(f"episodes_evaluated={len(succ)} success_rate={sum(succ)/len(succ):.4f} "
          f"mean_tail_err_m={sum(errs)/len(errs):.4f} thresh={args_cli.success_thresh}")
    print("EVAL_DONE")
    env.close()
