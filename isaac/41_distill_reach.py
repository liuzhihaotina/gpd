#!/usr/bin/env python3
"""蒸馏 harness v1：状态 teacher（定版 Reach ckpt）→ 视觉 student（DAgger）。

student 观测 = 三相机图（下采样）+ 本体感知；teacher 观测 = 状态（关节/目标/EE误差），
由 env 状态现算（与 ReachEnvCfg 口径一致），不需要第二个 env。
循环：student 在 sim 行动 → teacher 标每个访问状态 → student 监督回归 → 迭代。

用法（云上）：uv run --frozen isaaclab -p .../41_distill_reach.py --num_envs 16 --rounds 2
"""
import argparse
import sys
from pathlib import Path

import torch
import torch.nn as nn

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
parser.add_argument("--num_envs", type=int, default=16)
parser.add_argument("--rounds", type=int, default=2)
parser.add_argument("--ep_steps", type=int, default=120)
parser.add_argument("--teacher", default="/root/autodl-tmp/isaac_smoke/runs/reach/20261212_182800_n4096_seed42/model_1499.pt")
parser.add_argument("--usd", default=None)
add_launcher_args(parser)
args_cli = parser.parse_args()

sys.path.insert(0, str(Path(__file__).resolve().parent))
from vision_env_cfg import VisionEnvCfg, CAM
from reach_env_cfg import ReachEnvCfg, EE_BODY

from isaaclab.envs import ManagerBasedRLEnv
from isaaclab_rl.rsl_rl import RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg, RslRlMLPModelCfg, RslRlVecEnvWrapper
from isaaclab_rl.rsl_rl.utils import check_rsl_rl_version, create_rsl_rl_runner, handle_deprecated_rsl_rl_cfg
from isaaclab.utils import configclass
import isaaclab.envs.mdp as mdp


class StudentNet(nn.Module):
    """三相机 CNN + 本体 MLP → 6 维动作（5 臂相对 + 1 夹爪）。"""

    def __init__(self, proprio_dim=27):
        super().__init__()
        def cnn():
            return nn.Sequential(
                nn.Conv2d(3, 16, 5, 2), nn.ReLU(),
                nn.Conv2d(16, 32, 3, 2), nn.ReLU(),
                nn.Conv2d(32, 32, 3, 2), nn.ReLU(),
                nn.AdaptiveAvgPool2d(1), nn.Flatten())
        self.cw, self.ce, self.cd = cnn(), cnn(), cnn()
        self.mlp = nn.Sequential(nn.Linear(proprio_dim, 64), nn.ReLU(), nn.Linear(64, 64), nn.ReLU())
        self.head = nn.Sequential(nn.Linear(32 * 3 + 64, 128), nn.ReLU(), nn.Linear(128, 5))

    def forward(self, wrist, ext, depth, proprio):
        x = torch.cat([self.cw(wrist), self.ce(ext), self.cd(depth), self.mlp(proprio)], 1)
        return self.head(x)  # teacher raw 动作可超 ±1，tanh 会帽住导致 mse 地板


def downsample(img, hw):
    # img (N,H,W,C) 0..1 -> (N,3,h,w)
    t = img.permute(0, 3, 1, 2)
    return nn.functional.interpolate(t, size=hw, mode="area")


def reach_obs(env, last_act):
    """与 ReachEnvCfg 口径一致的状态观测 (N,33)。"""
    robot = env.scene["robot"]
    jp = robot.data.joint_pos.torch - robot.data.default_joint_pos.torch
    jv = robot.data.joint_vel.torch
    cmd = env.command_manager.get_command("ee_pose")[:, :3]
    ee = robot.find_bodies(EE_BODY)[0][0]
    from isaaclab.utils.math import combine_frame_transforms
    des_w, _ = combine_frame_transforms(robot.data.root_pos_w.torch, robot.data.root_quat_w.torch, cmd)
    err = robot.data.body_pos_w.torch[:, ee] - des_w
    return torch.cat([jp, jv, last_act[:, :5], cmd, err], 1)


with launch_simulation(VisionEnvCfg().sim, args_cli):
    cfg = VisionEnvCfg()
    cfg.scene.num_envs = args_cli.num_envs
    # 半分辨率渲染：student 下采样到 40x64/48x84，原生分辨率浪费显存（1024env 原生=26GB OOM）
    cfg.scene.wrist_cam.width //= 2
    cfg.scene.wrist_cam.height //= 2
    cfg.scene.ext_cam.width //= 2
    cfg.scene.ext_cam.height //= 2
    if args_cli.usd:
        cfg.scene.robot.spawn.usd_path = args_cli.usd
    # Reach 任务口径：命令/奖励/终止用 Reach（视觉骨架场景自带 cube 无妨）
    rcfg = ReachEnvCfg()
    cfg.commands = rcfg.commands
    cfg.events = rcfg.events
    cfg.scene.robot.init_state.joint_pos = {}  # 零位初始化，对齐 Reach 训练口径
    cfg.scene.robot.init_state.pos = (0.0, 0.0, 0.05)
    cfg.rewards = rcfg.rewards
    cfg.terminations = rcfg.terminations
    cfg.episode_length_s = rcfg.episode_length_s
    env = ManagerBasedRLEnv(cfg)
    robot = env.scene["robot"]

    @configclass
    class TeacherCfg(RslRlOnPolicyRunnerCfg):
        num_steps_per_env = 24
        max_iterations = 1500
        save_interval = 100
        experiment_name = "armpi_reach"
        logger = "tensorboard"
        actor = RslRlMLPModelCfg(hidden_dims=[256, 128, 64], activation="elu",
                                 distribution_cfg=RslRlMLPModelCfg.GaussianDistributionCfg(init_std=0.5))
        critic = RslRlMLPModelCfg(hidden_dims=[256, 128, 64], activation="elu")
        algorithm = RslRlPpoAlgorithmCfg(num_learning_epochs=5, num_mini_batches=4, learning_rate=1e-3,
                                         schedule="adaptive", gamma=0.99, lam=0.95, entropy_coef=0.005,
                                         desired_kl=0.01, max_grad_norm=1.0, value_loss_coef=1.0,
                                         use_clipped_value_loss=True, clip_param=0.2)

    # teacher 直接按 ckpt 维度建 MLPModel（33 obs / 5 act），不走 wrapper（wrapper 会用视觉 env 维度）
    from rsl_rl.models import MLPModel
    from tensordict import TensorDict
    _obs = TensorDict({"policy": torch.zeros(1, 33, device=env.device)}, batch_size=[1])
    teacher = MLPModel(_obs, {"policy": ["policy"]}, "policy", 5,
                       hidden_dims=[256, 128, 64], activation="elu",
                       distribution_cfg={"class_name": "GaussianDistribution", "init_std": 0.5}).to(env.device)
    _sd = torch.load(args_cli.teacher, map_location=env.device, weights_only=False)
    teacher.load_state_dict(_sd["actor_state_dict"])
    teacher.eval()

    student = StudentNet().to(env.device)
    opt = torch.optim.Adam(student.parameters(), lr=3e-4)
    buf = []
    for rnd in range(args_cli.rounds):
        obs, _ = env.reset()
        last_act = torch.zeros(env.num_envs, 5, device=env.device)
        for t in range(args_cli.ep_steps):
            w = downsample(obs["wrist"]["rgb"], (40, 64))
            e = downsample(obs["ext"]["rgb"], (48, 84))
            d = downsample(obs["depth"]["encoded"], (48, 84))
            proprio = torch.cat([obs["policy"][:, :22], last_act], 1)
            with torch.no_grad():
                s_act = student(w, e, d, proprio)
            g_open = torch.full((env.num_envs, 1), 1.0, device=env.device)  # 新语义 +1=开
            obs, rew, term, trunc, info = env.step(torch.cat([s_act, g_open], 1))
            with torch.no_grad():
                from tensordict import TensorDict
                t_act = teacher(TensorDict({"policy": reach_obs(env, last_act)}, batch_size=[env.num_envs]))
            buf.append(((w*255).byte().cpu(), (e*255).byte().cpu(), (d*255).byte().cpu(), proprio.cpu(), t_act.cpu()))
            last_act = s_act
        # 监督回归 teacher 标签
        ds = torch.utils.data.TensorDataset(*[torch.cat([b[i] for b in buf]) for i in range(5)])
        buf = []
        loader = torch.utils.data.DataLoader(ds, batch_size=256, shuffle=True)
        tot, n = 0.0, 0
        for epoch in range(3):
            for w, e, d, p, y in loader:
                w, e, d, p, y = [x.to(env.device) for x in (w, e, d, p, y)]
                w, e, d = w.float()/255, e.float()/255, d.float()/255
                pred = student(w, e, d, p)
                loss = nn.functional.mse_loss(pred, y)
                opt.zero_grad(); loss.backward(); opt.step()
                tot += loss.item() * len(y); n += len(y)
        print(f"round {rnd} distill_mse={tot/n:.5f} buffer={n}")
    torch.save(student.state_dict(), "/root/autodl-tmp/isaac_smoke/runs/distill_student.pt")
    # student 成功率评估（Reach 口径：尾段 EE 误差 < 2cm）
    succ = []
    obs, _ = env.reset()
    last_act = torch.zeros(env.num_envs, 5, device=env.device)
    errs = []
    for t in range(240):
        w = downsample(obs["wrist"]["rgb"], (40, 64))
        e = downsample(obs["ext"]["rgb"], (48, 84))
        d = downsample(obs["depth"]["encoded"], (48, 84))
        proprio = torch.cat([obs["policy"][:, :22], last_act], 1)
        with torch.no_grad():
            s_act = student(w, e, d, proprio)
        g_open = torch.full((env.num_envs, 1), 1.0, device=env.device)  # 新语义 +1=开
        obs, rew, term, trunc, info = env.step(torch.cat([s_act, g_open], 1))
        last_act = s_act
        robot = env.scene["robot"]
        ee = robot.find_bodies(EE_BODY)[0][0]
        from isaaclab.utils.math import combine_frame_transforms
        cmd = env.command_manager.get_command("ee_pose")[:, :3]
        des_w, _ = combine_frame_transforms(robot.data.root_pos_w.torch, robot.data.root_quat_w.torch, cmd)
        errs.append((robot.data.body_pos_w.torch[:, ee] - des_w).norm(dim=-1))
    m = torch.stack(errs[-30:]).mean(0)
    print("student_success_rate=%.4f tail_err=%.4f" % ((m < 0.02).float().mean().item(), m.mean().item()))
    print("DISTILL_SMOKE_OK")
    env.close()
