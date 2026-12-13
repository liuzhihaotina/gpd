#!/usr/bin/env python3
"""并行规模位姿图：4096 env 同一步的所有连杆/方块位置导出（不渲染，秒级）。

输出 npz：base/link5/gripper/cube/ee 的 (N,3) 世界坐标 + env_origins
"""
import argparse
import os
import sys

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
parser.add_argument("--num_envs", type=int, default=4096)
parser.add_argument("--steps", type=int, default=6)
parser.add_argument("--usd", default="/root/autodl-tmp/isaac_smoke/assets/fix3_tex_silver.usdc")
parser.add_argument("--rand-scale", type=float, default=0.3, help="随机动作幅值（动作空间单位）")
parser.add_argument("--pattern", action="store_true", help="棋盘式相反动作，制造位形差异")
parser.add_argument("--random", action="store_true", help="随机动作使各 env 位形发散")
parser.add_argument("--out", default="/root/autodl-tmp/isaac_smoke/scale4096.npz")
add_launcher_args(parser)
args_cli = parser.parse_args()

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lift_env_cfg import LiftEnvCfg, LiftSceneCfg

import numpy as np
import torch
import isaaclab.sim as sim_utils
from isaaclab.envs import ManagerBasedRLEnv
from isaaclab.utils import configclass


@configclass
class ScaleEnvCfg(LiftEnvCfg):
    scene: LiftSceneCfg = LiftSceneCfg(num_envs=args_cli.num_envs, env_spacing=0.6,
                                      replicate_physics=True)


with launch_simulation(ScaleEnvCfg().sim, args_cli):
    cfg = ScaleEnvCfg()
    cfg.scene.num_envs = args_cli.num_envs
    cfg.scene.robot.spawn.usd_path = args_cli.usd
    cfg.episode_length_s = 600.0
    env = ManagerBasedRLEnv(cfg)
    robot = env.scene["robot"]
    cube = env.scene["cube"]
    zero = torch.zeros(env.num_envs, env.action_manager.total_action_dim, device=env.device)
    for _ in range(args_cli.steps):
        if args_cli.random:
            a = (torch.rand_like(zero) * 2 - 1) * args_cli.rand_scale
            env.step(a)
        elif args_cli.pattern:
            # 棋盘式相反动作：让相邻环境位形明显发散（便于可视化"各环境独立演化"）
            sgn = torch.ones(env.num_envs, 1, device=env.device)
            ids = torch.arange(env.num_envs, device=env.device)
            side = int(round(env.num_envs ** 0.5))
            sgn = torch.where(((ids // side) + (ids % side)) % 2 == 0, 1.0, -1.0).unsqueeze(1)
            a = sgn.expand(-1, env.action_manager.total_action_dim) * 1.0
            a[:, -1] = sgn[:, 0]  # 夹爪也交替开关
            env.step(a)
        else:
            env.step(zero)

    o = env.scene.env_origins.cpu().numpy()
    def body(name):
        i = robot.find_bodies(name)[0][0]
        return robot.data.body_pos_w.torch[:, i].cpu().numpy()
    data = {
        "env_origins": o,
        "base": body("base_link"),
        "link3": body("link3"),
        "link5": body("link5"),
        "gripper": body("gripper_link"),
        "cube": cube.data.root_pos_w.torch.cpu().numpy(),
        "joint_pos": robot.data.joint_pos.torch.cpu().numpy(),
    }
    np.savez(args_cli.out, **data)
    print(f"SCALE_DUMP N={env.num_envs} span_x={np.ptp(o[:,0]):.1f}m span_y={np.ptp(o[:,1]):.1f}m -> {args_cli.out}")
    env.close()
