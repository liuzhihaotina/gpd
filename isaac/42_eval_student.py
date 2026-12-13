#!/usr/bin/env python3
"""student（蒸馏产物）成功率评估：Reach 口径尾段 EE 误差 < 2cm。"""
import argparse
import sys
from pathlib import Path

import torch

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
parser.add_argument("--num_envs", type=int, default=256)
parser.add_argument("--steps", type=int, default=240)
parser.add_argument("--weights", default="/root/autodl-tmp/isaac_smoke/runs/distill_student.pt")
parser.add_argument("--usd", default=None)
add_launcher_args(parser)
args_cli = parser.parse_args()

sys.path.insert(0, str(Path(__file__).resolve().parent))
from vision_env_cfg import VisionEnvCfg
from reach_env_cfg import ReachEnvCfg, EE_BODY
from importlib import import_module
m41 = import_module("41_distill_reach") if False else None
import importlib.util
spec = importlib.util.spec_from_file_location("m41", str(Path(__file__).resolve().parent / "41_distill_reach.py"))
# 只取 StudentNet/downsample 定义： exec 模块级到 class 定义为止
src = Path(__file__).resolve().parent / "41_distill_reach.py"
txt = src.read_text()
ns = {"__file__": str(src)}
_argv = sys.argv
sys.argv = ["41_distill_reach.py"]
exec(txt[:txt.index("with launch_simulation(")], ns)
sys.argv = _argv
StudentNet, downsample = ns["StudentNet"], ns["downsample"]

from isaaclab.envs import ManagerBasedRLEnv
from isaaclab.utils.math import combine_frame_transforms

with launch_simulation(VisionEnvCfg().sim, args_cli):
    cfg = VisionEnvCfg()
    cfg.scene.num_envs = args_cli.num_envs
    if args_cli.usd:
        cfg.scene.robot.spawn.usd_path = args_cli.usd
    rcfg = ReachEnvCfg()
    cfg.commands = rcfg.commands
    cfg.events = rcfg.events
    cfg.rewards = rcfg.rewards
    cfg.terminations = rcfg.terminations
    cfg.episode_length_s = rcfg.episode_length_s
    cfg.scene.robot.init_state.joint_pos = {}
    cfg.scene.robot.init_state.pos = (0.0, 0.0, 0.05)
    cfg.scene.wrist_cam.width //= 2
    cfg.scene.wrist_cam.height //= 2
    cfg.scene.ext_cam.width //= 2
    cfg.scene.ext_cam.height //= 2
    env = ManagerBasedRLEnv(cfg)
    robot = env.scene["robot"]
    ee = robot.find_bodies(EE_BODY)[0][0]
    student = StudentNet().to(env.device)
    student.load_state_dict(torch.load(args_cli.weights, map_location=env.device))
    student.eval()
    obs, _ = env.reset()
    last_act = torch.zeros(env.num_envs, 5, device=env.device)
    errs = []
    for t in range(args_cli.steps):
        w = downsample(obs["wrist"]["rgb"], (40, 64))
        e = downsample(obs["ext"]["rgb"], (48, 84))
        d = downsample(obs["depth"]["encoded"], (48, 84))
        proprio = torch.cat([obs["policy"][:, :22], last_act], 1)
        with torch.no_grad():
            s_act = student(w, e, d, proprio)
        g_open = torch.full((env.num_envs, 1), 1.0, device=env.device)  # 新语义 +1=开
        obs, rew, term, trunc, info = env.step(torch.cat([s_act, g_open], 1))
        last_act = s_act
        cmd = env.command_manager.get_command("ee_pose")[:, :3]
        des_w, _ = combine_frame_transforms(robot.data.root_pos_w.torch, robot.data.root_quat_w.torch, cmd)
        errs.append((robot.data.body_pos_w.torch[:, ee] - des_w).norm(dim=-1))
    m = torch.stack(errs[-30:]).mean(0)
    print("student_success_rate=%.4f tail_err=%.4f" % ((m < 0.02).float().mean().item(), m.mean().item()))
    print("STUDENT_EVAL_DONE")
    env.close()
