#!/usr/bin/env python3
"""云侧：夹爪开合符号探针——同一近景相机下渲染 5 个 r_joint 值，肉眼定开/闭方向。"""
import argparse
import math
import os
import sys

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
parser.add_argument("--usd", default="/root/autodl-tmp/isaac/armpi_ultra_tex.usdc")
parser.add_argument("--outdir", default="/root/autodl-tmp/isaac/grip_probe")
add_launcher_args(parser)
args_cli = parser.parse_args()

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from reach_env_cfg import USD

import torch
import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg, AssetBaseCfg
from isaaclab.envs import ManagerBasedRLEnv, ManagerBasedRLEnvCfg
from isaaclab.managers import ObservationGroupCfg, ObservationTermCfg, TerminationTermCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sensors import CameraCfg
from isaaclab.utils import configclass
import isaaclab.envs.mdp as mdp
from isaaclab_newton.physics import NewtonCfg
from isaaclab_newton.renderers import NewtonWarpRendererCfg

GRIP = ["r_joint", "l_joint", "l_in_joint", "l_out_joint", "r_in_joint", "r_out_joint"]
SIGN = {"r_joint": 1.0, "l_joint": -1.0, "l_in_joint": -1.0,
        "l_out_joint": 1.0, "r_in_joint": -1.0, "r_out_joint": 1.0}


def lookat_quat(pos, target, up=(0.0, 0.0, 1.0)):
    import numpy as np
    f = np.array(target, float) - np.array(pos, float)
    f /= np.linalg.norm(f)
    y = np.cross(np.array(up, float), f); y /= np.linalg.norm(y)
    z = np.cross(f, y)
    R = np.stack([f, y, z], axis=1)
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    s = math.sqrt(tr + 1.0) * 2
    return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s,
            (R[1, 0] - R[0, 1]) / s, 0.25 * s)


@configclass
class ProbeScene(InteractiveSceneCfg):
    robot: ArticulationCfg = ArticulationCfg(
        prim_path="{ENV_REGEX_NS}/Robot",
        spawn=sim_utils.UsdFileCfg(usd_path=USD),
        init_state=ArticulationCfg.InitialStateCfg(
            pos=(0.0, 0.0, 0.05),
            joint_pos={"joint1": 0.0, "joint2": 0.394, "joint3": -1.382, "joint4": -1.638,
                       "joint5": 0.0, "r_joint": 0.0, "l_joint": 0.0, "l_in_joint": 0.0,
                       "l_out_joint": 0.0, "r_in_joint": 0.0, "r_out_joint": 0.0}),
        actuators={
            "arm": ImplicitActuatorCfg(joint_names_expr=["joint[1-5]"],
                                       stiffness=100.0, damping=10.0, armature=0.05),
            "gripper": ImplicitActuatorCfg(joint_names_expr=GRIP,
                                           stiffness=100.0, damping=10.0, armature=0.05),
        },
    )
    cam: CameraCfg = CameraCfg(
        prim_path="{ENV_REGEX_NS}/Cam",
        offset=CameraCfg.OffsetCfg(pos=(0.45, -0.35, 0.30),
                                   rot=lookat_quat((0.45, -0.35, 0.30), (0.15, 0.0, 0.15)),
                                   convention="world"),
        spawn=sim_utils.PinholeCameraCfg(focal_length=35.0, focus_distance=400.0,
                                        horizontal_aperture=20.955, clipping_range=(0.02, 10.0)),
        width=480, height=480, data_types=["rgb"],
        renderer_cfg=NewtonWarpRendererCfg(), update_period=0.0,
    )
    light = AssetBaseCfg(prim_path="/World/light", spawn=sim_utils.DomeLightCfg(intensity=3000.0))


@configclass
class ObsCfg(ObservationGroupCfg):
    jp = ObservationTermCfg(func=mdp.joint_pos_rel)

    def __post_init__(self):
        self.concatenate_terms = True


@configclass
class ObsWrap:
    policy: ObsCfg = ObsCfg()


@configclass
class TermCfg:
    time_out = TerminationTermCfg(func=mdp.time_out, time_out=True)


@configclass
class EmptyCfg:
    pass


@configclass
class ProbeEnvCfg(ManagerBasedRLEnvCfg):
    scene: ProbeScene = ProbeScene(num_envs=1, env_spacing=1.0, replicate_physics=True)
    observations: ObsWrap = ObsWrap()
    terminations: TermCfg = TermCfg()
    actions: EmptyCfg = EmptyCfg()
    rewards: EmptyCfg = EmptyCfg()

    def __post_init__(self):
        self.decimation = 4
        self.episode_length_s = 100.0
        self.sim.dt = 1.0 / 120.0
        self.sim.physics = NewtonCfg()


with launch_simulation(ProbeEnvCfg().sim, args_cli):
    cfg = ProbeEnvCfg()
    cfg.scene.robot.spawn.usd_path = args_cli.usd
    env = ManagerBasedRLEnv(cfg)
    robot = env.scene["robot"]
    cam = env.scene["cam"]
    ids, names = robot.find_joints(GRIP)
    sign = torch.tensor([SIGN[n] for n in names], device=env.device)
    os.makedirs(args_cli.outdir, exist_ok=True)
    from PIL import Image
    env.reset()
    for val in [-1.2, -0.6, 0.0, 0.6, 1.2]:
        target = torch.full((1, len(ids)), val, device=env.device) * sign[None, :]
        for _ in range(40):
            robot.set_joint_position_target_index(target=target, joint_ids=ids)
            robot.write_data_to_sim()
            env.sim.step()
            robot.update(env.sim.cfg.dt)
            cam.update(env.sim.cfg.dt)
        rgb = cam.data.output["rgb"][0, ..., :3].cpu().numpy().astype("uint8")
        Image.fromarray(rgb).save(os.path.join(args_cli.outdir, f"grip_{val:+.1f}.png"))
        print("saved", val)
    env.close()
print("PROBE_DONE")
