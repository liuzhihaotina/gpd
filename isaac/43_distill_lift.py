#!/usr/bin/env python3
"""Lift 蒸馏：状态 teacher（Lift16 ckpt）→ 三相机视觉 student（DAgger）。

student 观测 = wrist RGB 40x64 + ext RGB 48x84 + depth 48x84 + 本体（joint pos/vel + last_action 28维）
teacher 观测 = LiftObsPolicyCfg 32 维（joint pos/vel + last_action + cube_rel_ee + cube_height）
动作 6 维（5 臂相对 + 1 夹爪耦合），与 LiftEnvCfg 一致。

用法：uv run --frozen isaaclab -p .../43_distill_lift.py --num_envs 32 --rounds 1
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
parser.add_argument("--teacher", default="/root/autodl-tmp/isaac_smoke/runs/lift/20261216_002009_n4096_seed42/model_2999.pt")
parser.add_argument("--usd", default=None)
add_launcher_args(parser)
args_cli = parser.parse_args()

sys.path.insert(0, str(Path(__file__).resolve().parent))
from vision_env_cfg import VisionEnvCfg, CAM

from isaaclab.envs import ManagerBasedRLEnv
from isaaclab_rl.rsl_rl import RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg, RslRlMLPModelCfg, RslRlVecEnvWrapper
from isaaclab_rl.rsl_rl.utils import check_rsl_rl_version, create_rsl_rl_runner, handle_deprecated_rsl_rl_cfg
from isaaclab.utils import configclass
import isaaclab.envs.mdp as mdp


class StudentNet(nn.Module):
    """三相机 CNN + 本体 MLP → 6 维动作（5 臂相对 + 1 夹爪）。"""

    def __init__(self, proprio_dim=28):
        super().__init__()
        def cnn():
            return nn.Sequential(
                nn.Conv2d(3, 16, 5, 2), nn.ReLU(),
                nn.Conv2d(16, 32, 3, 2), nn.ReLU(),
                nn.Conv2d(32, 32, 3, 2), nn.ReLU(),
                nn.AdaptiveAvgPool2d(1), nn.Flatten())
        self.cw, self.ce, self.cd = cnn(), cnn(), cnn()
        self.mlp = nn.Sequential(nn.Linear(proprio_dim, 64), nn.ReLU(), nn.Linear(64, 64), nn.ReLU())
        self.head = nn.Sequential(nn.Linear(32 * 3 + 64, 128), nn.ReLU(), nn.Linear(128, 6))

    def forward(self, wrist, ext, depth, proprio):
        x = torch.cat([self.cw(wrist), self.ce(ext), self.cd(depth), self.mlp(proprio)], 1)
        return self.head(x)  # teacher raw 动作可超 ±1，tanh 会帽住导致 mse 地板


def downsample(img, hw):
    # img (N,H,W,C) 0..1 -> (N,3,h,w)
    t = img.permute(0, 3, 1, 2)
    return nn.functional.interpolate(t, size=hw, mode="area")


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
    env = ManagerBasedRLEnv(cfg)
    robot = env.scene["robot"]

    # teacher: 按 ckpt 维度建 MLPModel（32 obs / 6 act）
    from rsl_rl.models import MLPModel
    from tensordict import TensorDict
    _obs = TensorDict({"policy": torch.zeros(1, 32, device=env.device)}, batch_size=[1])
    teacher = MLPModel(_obs, {"policy": ["policy"]}, "policy", 6,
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
        last_act = torch.zeros(env.num_envs, 6, device=env.device)
        for t in range(args_cli.ep_steps):
            w = downsample(obs["wrist"]["rgb"], (40, 64))
            e = downsample(obs["ext"]["rgb"], (48, 84))
            d = downsample(obs["depth"]["encoded"], (48, 84))
            proprio = torch.cat([obs["policy"][:, :22], last_act], 1)  # joint pos/vel + last action
            with torch.no_grad():
                s_act = student(w, e, d, proprio)
            obs, rew, term, trunc, info = env.step(s_act)
            with torch.no_grad():
                from tensordict import TensorDict
                t_act = teacher(TensorDict({"policy": obs["policy"]}, batch_size=[env.num_envs]))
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
    torch.save(student.state_dict(), "/root/autodl-tmp/isaac_smoke/runs/distill_lift_student.pt")
    print("DISTILL_SMOKE_OK")
    env.close()

