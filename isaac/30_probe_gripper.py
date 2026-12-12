#!/usr/bin/env python3
"""阶段 2 前置：夹爪开合方向探针。r_joint=+0.8 / -0.8 时测 l_link↔r_link 距离。"""
import argparse
import sys
import torch

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
add_launcher_args(parser)
args_cli = parser.parse_args()

sys.path.insert(0, "/root/autodl-tmp/isaac_smoke/assets")
from reach_env_cfg import ReachSceneCfg, USD, ARM_JOINTS, GRIP_JOINTS

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg
from isaaclab.envs import ManagerBasedRLEnv, ManagerBasedRLEnvCfg
from isaaclab.managers import ObservationGroupCfg, ObservationTermCfg, TerminationTermCfg
from isaaclab.utils import configclass
import isaaclab.envs.mdp as mdp
from isaaclab_newton.physics import NewtonCfg


@configclass
class ProbeCfg(ManagerBasedRLEnvCfg):
    scene = ReachSceneCfg(num_envs=4, env_spacing=1.0)
    observations: object = None
    actions: object = None
    rewards: object = None
    terminations: object = None

    def __post_init__(self):
        self.decimation = 4
        self.episode_length_s = 100.0
        self.sim.dt = 1.0 / 120.0
        self.sim.physics = NewtonCfg()
        self.observations = type("O", (), {})()
        self.observations.policy = type("P", (ObservationGroupCfg,), {})()
        self.observations.policy.joint_pos = ObservationTermCfg(func=mdp.joint_pos)
        self.actions = type("A", (), {})()
        self.actions.arm = mdp.JointPositionActionCfg(
            asset_name="robot", joint_names=[".*"], scale=0.0, use_default_offset=True)
        self.terminations = type("T", (), {})()
        self.terminations.time_out = TerminationTermCfg(func=mdp.time_out, time_out=True)


with launch_simulation(ProbeCfg().sim, args_cli):
    env = ManagerBasedRLEnv(ProbeCfg())
    robot = env.scene["robot"]
    li = robot.find_bodies("l_link")[0][0]
    ri = robot.find_bodies("r_link")[0][0]
    ids = {n: i for i, n in enumerate(robot.joint_names)}
    signs = {"r_joint": 1, "l_joint": -1, "l_in_joint": -1, "l_out_joint": 1,
             "r_in_joint": -1, "r_out_joint": 1}
    env.reset()
    for val in (0.8, -0.8, 0.0):
        tgt = robot.data.default_joint_pos.torch.clone()
        for j, s in signs.items():
            tgt[:, ids[j]] = s * val
        for _ in range(80):
            robot.set_joint_position_target_index(target=tgt, joint_ids=list(range(len(robot.joint_names))))
            robot.write_data_to_sim()
            env.sim.step()
            robot.update(env.sim.cfg.dt)
        d = (robot.data.body_pos_w.torch[:, li] - robot.data.body_pos_w.torch[:, ri]).norm(dim=-1)
        print(f"r_joint={val:+.1f}  finger_dist={d.mean().item():.4f} m")
    env.close()
