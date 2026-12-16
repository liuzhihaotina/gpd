#!/usr/bin/env python3
"""Lift 蒸馏诊断：teacher / student / student+teacher夹爪 三种策略对比 + 逐维动作误差。

用法：uv run --frozen isaaclab -p .../45_diag_lift.py --num_envs 16 --steps 100
"""
import argparse
import sys
from pathlib import Path

import torch

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
parser.add_argument("--num_envs", type=int, default=16)
parser.add_argument("--steps", type=int, default=100)
parser.add_argument("--teacher", default="/root/autodl-tmp/isaac_smoke/runs/lift/20261216_002009_n4096_seed42/model_2999.pt")
parser.add_argument("--weights", default="/root/autodl-tmp/isaac_smoke/runs/distill_lift_student.pt")
parser.add_argument("--usd", default="/root/autodl-tmp/isaac_smoke/assets/usd_fix3/armpi_ultra_fix3/armpi_ultra_fix3.usda")
add_launcher_args(parser)
args_cli = parser.parse_args()

sys.path.insert(0, str(Path(__file__).resolve().parent))
from vision_env_cfg import VisionEnvCfg
from lift_env_cfg import cube_pos, LIFT_GOAL

from isaaclab.envs import ManagerBasedRLEnv


class StudentNet(torch.nn.Module):
    """三相机 CNN（保留空间特征 flatten，不做全局池化）+ 本体 MLP → 6 维动作。"""

    def __init__(self, proprio_dim=28):
        super().__init__()
        def cnn():
            return torch.nn.Sequential(
                torch.nn.Conv2d(3, 16, 5, 2), torch.nn.ReLU(),
                torch.nn.Conv2d(16, 32, 3, 2), torch.nn.ReLU(),
                torch.nn.Conv2d(32, 32, 3, 2), torch.nn.ReLU())
        self.cw, self.ce, self.cd = cnn(), cnn(), cnn()
        wf, ef = 32 * 3 * 6, 32 * 4 * 9   # wrist 40x64; ext/depth 48x84
        self.mlp = torch.nn.Sequential(torch.nn.Linear(proprio_dim, 64), torch.nn.ReLU(), torch.nn.Linear(64, 64), torch.nn.ReLU())
        self.head = torch.nn.Sequential(torch.nn.Linear(wf + 2 * ef + 64, 256), torch.nn.ReLU(),
                                  torch.nn.Linear(256, 128), torch.nn.ReLU(), torch.nn.Linear(128, 6))

    def forward(self, wrist, ext, depth, proprio):
        x = torch.cat([self.cw(wrist).flatten(1), self.ce(ext).flatten(1),
                       self.cd(depth).flatten(1), self.mlp(proprio)], 1)
        return self.head(x)


def downsample(img, hw):
    t = img.permute(0, 3, 1, 2)
    return torch.nn.functional.interpolate(t, size=hw, mode="area")


with launch_simulation(VisionEnvCfg().sim, args_cli):
    cfg = VisionEnvCfg()
    cfg.scene.num_envs = args_cli.num_envs
    cfg.scene.wrist_cam.width //= 2
    cfg.scene.wrist_cam.height //= 2
    cfg.scene.ext_cam.width //= 2
    cfg.scene.ext_cam.height //= 2
    cfg.scene.robot.spawn.usd_path = args_cli.usd
    cfg.events.grasp_start.params["frac"] = 0.0
    env = ManagerBasedRLEnv(cfg)
    from rsl_rl.models import MLPModel
    from tensordict import TensorDict
    _o = TensorDict({"policy": torch.zeros(1, 32, device=env.device)}, batch_size=[1])
    teacher = MLPModel(_o, {"policy": ["policy"]}, "policy", 6,
                       hidden_dims=[256, 128, 64], activation="elu",
                       distribution_cfg={"class_name": "GaussianDistribution", "init_std": 0.5}).to(env.device)
    teacher.load_state_dict(torch.load(args_cli.teacher, map_location=env.device, weights_only=False)["actor_state_dict"])
    teacher.eval()
    student = StudentNet().to(env.device)
    student.load_state_dict(torch.load(args_cli.weights, map_location=env.device))
    student.eval()

    def run(mode):
        obs, _ = env.reset()
        last_act = torch.zeros(env.num_envs, 6, device=env.device)
        best = torch.zeros(env.num_envs, device=env.device)
        sq, cnt = torch.zeros(6, device=env.device), 0
        for t in range(args_cli.steps):
            w = downsample(obs["wrist"]["rgb"].float(), (40, 64)) / 255.0
            e = downsample(obs["ext"]["rgb"].float(), (48, 84)) / 255.0
            d = downsample(obs["depth"]["encoded"].float(), (48, 84)) / 255.0
            proprio = torch.cat([obs["policy"][:, :22], last_act], 1)
            with torch.no_grad():
                t_act = teacher(TensorDict({"policy": obs["policy"]}, batch_size=[env.num_envs]))
                s_act = student(w, e, d, proprio)
            tc = t_act.clamp(-5, 5)
            sc = s_act.clamp(-5, 5)
            sq += ((s_act - t_act) ** 2).sum(0); cnt += env.num_envs
            if mode == "teacher":
                act = tc
            elif mode == "student":
                act = sc
            elif mode == "student_arm":
                act = sc.clone(); act[:, 5] = tc[:, 5]
            elif mode == "teacher_arm":
                act = tc.clone(); act[:, 5] = sc[:, 5]
            obs, rew, term, trunc, info = env.step(act)
            last_act = act
            best = torch.maximum(best, cube_pos(env)[:, 2])
        cz = cube_pos(env)[:, 2]
        print(f"{mode:12s} end_z_mean={cz.mean().item():.4f} end>0.10={(cz>0.10).float().mean().item():.3f} "
              f"best>0.10={(best>0.10).float().mean().item():.3f} mse_dims={[round(x,2) for x in (sq/(cnt*6)).tolist()]}")

    for m in ["teacher", "student", "student_arm", "teacher_arm"]:
        run(m)
    env.close()
