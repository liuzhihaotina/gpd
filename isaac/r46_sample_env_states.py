#!/usr/bin/env python3
"""从 4096 env 的同一步里抽 K 个环境的真实关节状态（供逐个渲染成特写组图）。"""
import argparse, os, sys
from isaaclab.app import add_launcher_args, launch_simulation
parser = argparse.ArgumentParser()
parser.add_argument("--num_envs", type=int, default=4096)
parser.add_argument("--steps", type=int, default=40)
parser.add_argument("--k", type=int, default=12)
parser.add_argument("--usd", default="/root/autodl-tmp/isaac_smoke/assets/fix3_tex_silver.usdc")
parser.add_argument("--ckpt", default="", help="可选策略；空=棋盘式动作")
parser.add_argument("--ids", default="", help="固定抽取的 env id，逗号分隔")
parser.add_argument("--out", default="/root/autodl-tmp/isaac_smoke/env_samples.npz")
add_launcher_args(parser)
args_cli = parser.parse_args()
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lift_env_cfg import LiftEnvCfg, LiftSceneCfg
import numpy as np, torch, isaaclab.sim as sim_utils
from isaaclab.envs import ManagerBasedRLEnv
from isaaclab.utils import configclass

@configclass
class Cfg(LiftEnvCfg):
    scene: LiftSceneCfg = LiftSceneCfg(num_envs=args_cli.num_envs, env_spacing=0.6, replicate_physics=True)

with launch_simulation(Cfg().sim, args_cli):
    cfg = Cfg(); cfg.scene.num_envs = args_cli.num_envs
    cfg.scene.robot.spawn.usd_path = args_cli.usd
    cfg.episode_length_s = 600.0
    env = ManagerBasedRLEnv(cfg)
    robot = env.scene["robot"]; cube = env.scene["cube"]
    policy = None
    if args_cli.ckpt:
        from isaaclab_rl.rsl_rl import (RslRlMLPModelCfg, RslRlOnPolicyRunnerCfg,
                                        RslRlPpoAlgorithmCfg, RslRlVecEnvWrapper)
        from isaaclab_rl.rsl_rl.utils import (check_rsl_rl_version, create_rsl_rl_runner,
                                             handle_deprecated_rsl_rl_cfg)
        @configclass
        class AgentCfg(RslRlOnPolicyRunnerCfg):
            num_steps_per_env = 24
            experiment_name = "samples"
            actor = RslRlMLPModelCfg(hidden_dims=[256,128,64], activation="elu",
                                     distribution_cfg=RslRlMLPModelCfg.GaussianDistributionCfg(init_std=0.5, std_type="scalar"))
            critic = RslRlMLPModelCfg(hidden_dims=[256,128,64], activation="elu")
            algorithm = RslRlPpoAlgorithmCfg(num_learning_epochs=5, num_mini_batches=4, learning_rate=1e-3,
                                             schedule="adaptive", gamma=0.99, lam=0.95, entropy_coef=0.005,
                                             desired_kl=0.01, max_grad_norm=1.0, value_loss_coef=1.0,
                                             use_clipped_value_loss=True, clip_param=0.2)
        wrapped = RslRlVecEnvWrapper(env)
        runner = create_rsl_rl_runner(wrapped, handle_deprecated_rsl_rl_cfg(AgentCfg(), check_rsl_rl_version()), log_dir=None)
        runner.load(args_cli.ckpt)
        policy = runner.get_inference_policy(device=env.device)
        obs = wrapped.get_observations()
        for _ in range(args_cli.steps):
            obs, _, _, _ = wrapped.step(policy(obs).detach())
    else:
        side = int(round(env.num_envs ** 0.5))
        ids = torch.arange(env.num_envs, device=env.device)
        sgn = torch.where(((ids // side) + (ids % side)) % 2 == 0, 1.0, -1.0).unsqueeze(1)
        a = sgn.expand(-1, env.action_manager.total_action_dim) * 1.0
        for _ in range(args_cli.steps):
            env.step(a)
    jn = list(robot.joint_names)
    if args_cli.ids:
        pick = np.array([int(v) for v in args_cli.ids.split(",")], dtype=np.int64)
    else:
        pick = torch.randperm(env.num_envs)[:args_cli.k].cpu().numpy()
    q = robot.data.joint_pos.torch[pick].cpu().numpy()
    cp_w = cube.data.root_pos_w.torch[pick].cpu().numpy()
    org = env.scene.env_origins[pick].cpu().numpy()
    cp_rel = cp_w - org                      # 相对环境原点（渲染时用）
    np.savez(args_cli.out, joints=q, cube=cp_rel, cube_world=cp_w, origins=org,
             joint_names=np.array(jn), env_ids=pick)
    print("SAMPLES", args_cli.k, "joints", q.shape, "->", args_cli.out)
    print("env_ids", pick.tolist())
    env.close()
