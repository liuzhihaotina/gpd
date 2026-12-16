#!/usr/bin/env python3
"""Lift 蒸馏：状态 teacher（Lift16 ckpt）→ 三相机视觉 student（warmup BC + DAgger）。

修正：teacher 标签与观测同一时刻（step 前算）。
阶段1（warmup）：teacher 在环境里行动，收集 (三相机图, 本体, teacher动作)，监督训 student；
阶段2（DAgger）：student 行动，teacher 给每个访问状态打标签，student 回归。
student 观测 = wrist RGB 40x64 + ext RGB 48x84 + depth 48x84 + 本体 28 维（joint pos/vel 22 + last_action 6）
teacher 观测 = obs["policy"] 32 维；动作 6 维（5 臂相对 + 1 夹爪耦合）。

用法：uv run --frozen isaaclab -p .../43_distill_lift.py --num_envs 64 --warmup 2 --rounds 6
"""
import argparse
import sys
from pathlib import Path

import torch
import torch.nn as nn

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
parser.add_argument("--num_envs", type=int, default=64)
parser.add_argument("--warmup", type=int, default=2)
parser.add_argument("--rounds", type=int, default=6)
parser.add_argument("--clip", type=float, default=5.0)
parser.add_argument("--mix", type=float, default=0.5, help="DAgger 动作混合：teacher 占比")
parser.add_argument("--ep_steps", type=int, default=120)
parser.add_argument("--teacher", default="/root/autodl-tmp/isaac_smoke/runs/lift/20261216_002009_n4096_seed42/model_2999.pt")
parser.add_argument("--usd", default=None)
add_launcher_args(parser)
args_cli = parser.parse_args()

sys.path.insert(0, str(Path(__file__).resolve().parent))
from vision_env_cfg import VisionEnvCfg

from isaaclab.envs import ManagerBasedRLEnv


class StudentNet(nn.Module):
    """三相机 CNN（保留空间特征 flatten，不做全局池化）+ 本体 MLP → 6 维动作。"""

    def __init__(self, proprio_dim=28):
        super().__init__()
        def cnn():
            return nn.Sequential(
                nn.Conv2d(3, 16, 5, 2), nn.ReLU(),
                nn.Conv2d(16, 32, 3, 2), nn.ReLU(),
                nn.Conv2d(32, 32, 3, 2), nn.ReLU())
        self.cw, self.ce, self.cd = cnn(), cnn(), cnn()
        wf, ef = 32 * 3 * 6, 32 * 4 * 9   # wrist 40x64; ext/depth 48x84
        self.mlp = nn.Sequential(nn.Linear(proprio_dim, 64), nn.ReLU(), nn.Linear(64, 64), nn.ReLU())
        self.head = nn.Sequential(nn.Linear(wf + 2 * ef + 64, 256), nn.ReLU(),
                                  nn.Linear(256, 128), nn.ReLU(), nn.Linear(128, 6))

    def forward(self, wrist, ext, depth, proprio):
        x = torch.cat([self.cw(wrist).flatten(1), self.ce(ext).flatten(1),
                       self.cd(depth).flatten(1), self.mlp(proprio)], 1)
        return self.head(x)


def downsample(img, hw):
    t = img.permute(0, 3, 1, 2)
    return nn.functional.interpolate(t, size=hw, mode="area")


def pack_obs(obs, last_act):
    w = downsample(obs["wrist"]["rgb"].float(), (40, 64))
    e = downsample(obs["ext"]["rgb"].float(), (48, 84))
    d = downsample(obs["depth"]["encoded"].float(), (48, 84))
    proprio = torch.cat([obs["policy"][:, :22], last_act], 1)
    return w, e, d, proprio


def train_student(student, opt, buf, epochs=3):
    ds = torch.utils.data.TensorDataset(*[torch.cat([b[i] for b in buf]) for i in range(5)])
    loader = torch.utils.data.DataLoader(ds, batch_size=256, shuffle=True)
    tot, n = 0.0, 0
    student.train()
    for epoch in range(epochs):
        for w, e, d, p, y in loader:
            w, e, d, p, y = [x.to(next(student.parameters()).device) for x in (w, e, d, p, y)]
            w, e, d = w.float() / 255, e.float() / 255, d.float() / 255
            pred = student(w, e, d, p)
            loss = nn.functional.mse_loss(pred, y)
            opt.zero_grad(); loss.backward()
            nn.utils.clip_grad_norm_(student.parameters(), 1.0)
            opt.step()
            tot += loss.item() * len(y); n += len(y)
    student.eval()
    return tot / max(n, 1)


with launch_simulation(VisionEnvCfg().sim, args_cli):
    cfg = VisionEnvCfg()
    cfg.scene.num_envs = args_cli.num_envs
    cfg.scene.wrist_cam.width //= 2
    cfg.scene.wrist_cam.height //= 2
    cfg.scene.ext_cam.width //= 2
    cfg.scene.ext_cam.height //= 2
    if args_cli.usd:
        cfg.scene.robot.spawn.usd_path = args_cli.usd
    env = ManagerBasedRLEnv(cfg)
    robot = env.scene["robot"]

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
    opt = torch.optim.Adam(student.parameters(), lr=1e-4)

    def collect(policy, steps):
        obs, _ = env.reset()
        last_act = torch.zeros(env.num_envs, 6, device=env.device)
        buf = []
        for t in range(steps):
            w, e, d, proprio = pack_obs(obs, last_act)
            with torch.no_grad():
                if policy == "teacher":
                    act = teacher(TensorDict({"policy": obs["policy"]}, batch_size=[env.num_envs]))
                else:
                    act = student(w, e, d, proprio)
            # teacher 标签：与当前 obs 同一时刻
            with torch.no_grad():
                t_act = teacher(TensorDict({"policy": obs["policy"]}, batch_size=[env.num_envs]))
            buf.append((w.clamp(0,255).byte().cpu(), e.clamp(0,255).byte().cpu(), d.clamp(0,255).byte().cpu(),
                        proprio.cpu(), t_act.clamp(-args_cli.clip, args_cli.clip).cpu()))
            if policy == "teacher":
                applied = t_act.clamp(-args_cli.clip, args_cli.clip)
            else:
                applied = (args_cli.mix * t_act.clamp(-args_cli.clip, args_cli.clip)
                           + (1 - args_cli.mix) * act).clamp(-args_cli.clip, args_cli.clip)
            obs, rew, term, trunc, info = env.step(applied)
            last_act = applied
        return buf

    warmup_buf = []
    for rnd in range(args_cli.warmup):
        buf = collect("teacher", args_cli.ep_steps)
        warmup_buf.extend(buf)
        mse = train_student(student, opt, buf)
        print(f"warmup {rnd} distill_mse={mse:.5f} buffer={len(buf)*args_cli.num_envs}")
    for rnd in range(args_cli.rounds):
        buf = collect("student", args_cli.ep_steps)
        mse = train_student(student, opt, buf + warmup_buf)
        print(f"round {rnd} distill_mse={mse:.5f} buffer={len(buf)*args_cli.num_envs}")
        torch.save(student.state_dict(), "/root/autodl-tmp/isaac_smoke/runs/distill_lift_student.pt")
    torch.save(student.state_dict(), "/root/autodl-tmp/isaac_smoke/runs/distill_lift_student.pt")
    print("DISTILL_SMOKE_OK")
    env.close()
