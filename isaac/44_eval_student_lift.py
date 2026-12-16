#!/usr/bin/env python3
"""Lift 视觉 student 评估：从 canonical 起点（无课程）跑 300 步，统计抬升成功率。"""
import argparse
import sys
from pathlib import Path

import torch

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
parser.add_argument("--num_envs", type=int, default=256)
parser.add_argument("--steps", type=int, default=300)
parser.add_argument("--weights", default="/root/autodl-tmp/isaac_smoke/runs/distill_lift_student.pt")
parser.add_argument("--usd", default=None)
add_launcher_args(parser)
args_cli = parser.parse_args()

sys.path.insert(0, str(Path(__file__).resolve().parent))
from vision_env_cfg import VisionEnvCfg
from lift_env_cfg import cube_pos, LIFT_GOAL
import importlib.util
# 只取 StudentNet/downsample 定义
src = Path(__file__).resolve().parent / "43_distill_lift.py"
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
    cfg.scene.wrist_cam.width //= 2
    cfg.scene.wrist_cam.height //= 2
    cfg.scene.ext_cam.width //= 2
    cfg.scene.ext_cam.height //= 2
    cfg.events.grasp_start.params["frac"] = 0.0  # 评估：canonical 起点，无课程
    env = ManagerBasedRLEnv(cfg)
    robot = env.scene["robot"]
    student = StudentNet().to(env.device)
    student.load_state_dict(torch.load(args_cli.weights, map_location=env.device))
    student.eval()
    obs, _ = env.reset()
    last_act = torch.zeros(env.num_envs, 6, device=env.device)
    best = torch.zeros(env.num_envs, device=env.device)
    rj_idx = robot.joint_names.index("r_joint")
    for t in range(args_cli.steps):
        w = downsample(obs["wrist"]["rgb"].float(), (40, 64)) / 255.0
        e = downsample(obs["ext"]["rgb"].float(), (120, 212)) / 255.0
        d = downsample(obs["depth"]["encoded"].float(), (120, 212)) / 255.0
        proprio = torch.cat([obs["policy"][:, :22], last_act], 1)
        with torch.no_grad():
            s_act = student(w, e, d, proprio).clamp(-5.0, 5.0)
        obs, rew, term, trunc, info = env.step(s_act)
        last_act = s_act
        cz = cube_pos(env)[:, 2]
        best = torch.maximum(best, cz)
    cz_end = cube_pos(env)[:, 2]
    print("student_lift: best_z_mean=%.3f best>0.10 frac=%.3f end_z_mean=%.3f end>0.10 frac=%.3f" % (
        best.mean().item(), (best > 0.10).float().mean().item(),
        cz_end.mean().item(), (cz_end > 0.10).float().mean().item()))
    print("STUDENT_EVAL_DONE")
    env.close()
