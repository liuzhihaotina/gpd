#!/usr/bin/env python3
"""逐关节 FK 校验：sim 实测 tip vs 本地 URDF FK 预测，定位 USD 运动学偏差。"""
import argparse
import importlib.util
import sys
from pathlib import Path

import numpy as np
import torch

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
add_launcher_args(parser)
args_cli = parser.parse_args()

sys.path.insert(0, str(Path(__file__).resolve().parent))
from lift_env_cfg import LiftEnvCfg, grasp_pos, GRIP_SIGNS
from isaaclab.envs import ManagerBasedRLEnv
ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5"]

spec = importlib.util.spec_from_file_location("s34", str(Path(__file__).resolve().parent / "34_solve_grasp_poses.py"))
s34 = importlib.util.module_from_spec(spec)
spec.loader.exec_module(s34)
fk = s34.FK()
HOME = np.array(s34.HOME_RAD)

with launch_simulation(LiftEnvCfg().sim, args_cli):
    cfg = LiftEnvCfg()
    cfg.scene.num_envs = 1
    env = ManagerBasedRLEnv(cfg)
    robot = env.scene["robot"]
    ids = {n: i for i, n in enumerate(robot.joint_names)}
    env.reset()
    for k, jname in enumerate(ARM_JOINTS):
        for delta in (-0.5, 0.5):
            q = HOME.copy()
            q[k] += delta
            tgt = robot.data.default_joint_pos.torch.clone()
            tgt[0, [ids[j] for j in ARM_JOINTS]] = torch.tensor(q, device=env.device, dtype=torch.float32)
            for j, s in GRIP_SIGNS.items():
                tgt[0, ids[j]] = s * 0.8
            robot.set_joint_position_target_index(target=tgt, joint_ids=list(ids.values()))
            for _ in range(60):
                robot.write_data_to_sim()
                env.sim.step()
                robot.update(env.sim.cfg.dt)
            sim_tip = grasp_pos(env)[0].cpu().numpy()
            fk_tip = fk.tip(q, 0.8) + np.array([0, 0, 0.04])
            err = np.linalg.norm(sim_tip - fk_tip)
            print(f"{jname} delta={delta:+.1f} err={err*1000:6.1f}mm  sim={np.round(sim_tip,3)} fk={np.round(fk_tip,3)}")
    env.close()
