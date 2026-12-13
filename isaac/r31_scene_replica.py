#!/usr/bin/env python3
"""云侧：真机场景复刻渲染（D435i 外部视角近似外参 + 白桌 + 红块 + 米色墙）。

对照真实帧 docs 采集集 frames/000_ext.jpg 调取景；非精确标定（用户明确给不了准确外参）。
用法：uv run isaaclab -p .../31_scene_replica.py --usd <tex.usdc> --out <png> [--checkpoint <pt>]
"""
import argparse
import math
import os
import sys

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
parser.add_argument("--usd", default="/root/autodl-tmp/isaac/armpi_ultra_tex.usdc")
parser.add_argument("--out", default="/root/autodl-tmp/isaac/replica_ext.png")
parser.add_argument("--checkpoint", default="")
parser.add_argument("--steps", type=int, default=30)
parser.add_argument("--frames-dir", default="", help="非空则逐帧存 PNG 序列（录视频）")
add_launcher_args(parser)
args_cli = parser.parse_args()

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from reach_env_cfg import ReachEnvCfg, ReachSceneCfg, EE_BODY, USD

import torch
import isaaclab.sim as sim_utils
from isaaclab.assets import AssetBaseCfg, RigidObjectCfg, ArticulationCfg
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.envs import ManagerBasedRLEnv
from isaaclab.sensors import CameraCfg
from isaaclab.utils import configclass
from isaaclab_newton.renderers import NewtonWarpRendererCfg
from isaaclab_newton.physics import NewtonCfg


def lookat_quat(pos, target, up=(0.0, 0.0, 1.0)):
    import numpy as np
    f = np.array(target, float) - np.array(pos, float)
    f /= np.linalg.norm(f)
    y = np.cross(np.array(up, float), f); y /= np.linalg.norm(y)
    z = np.cross(f, y)
    R = np.stack([f, y, z], axis=1)
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w = 0.25 * s; x = (R[2, 1] - R[1, 2]) / s
        yq = (R[0, 2] - R[2, 0]) / s; zq = (R[1, 0] - R[0, 1]) / s
    else:
        i = int(np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
        if i == 0:
            s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
            w = (R[2, 1] - R[1, 2]) / s; x = 0.25 * s
            yq = (R[0, 1] + R[1, 0]) / s; zq = (R[0, 2] + R[2, 0]) / s
        elif i == 1:
            s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
            w = (R[0, 2] - R[2, 0]) / s; x = (R[0, 1] + R[1, 0]) / s
            yq = 0.25 * s; zq = (R[1, 2] + R[2, 1]) / s
        else:
            s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
            w = (R[1, 0] - R[0, 1]) / s; x = (R[0, 2] + R[2, 0]) / s
            yq = (R[1, 2] + R[2, 1]) / s; zq = 0.25 * s
    return (x, yq, zq, w)


# D435i RGB 848x480, hFOV≈69.4° -> focal≈15.1mm (aperture 20.955)
EXT_POS = (0.55, -0.15, 0.16)
EXT_TGT = (0.05, 0.0, 0.12)
# 真机 HOME（舵机值变化参考 + armpi_droid_mapping）：ID2 500 ID3 109 ID4 830 ID5 594 ID6 500
D = 0.24 * 3.141592653589793 / 180.0
HOME_JOINTS = {"joint1": 0.0, "joint2": -(500 - 594) * D, "joint3": -(830 - 500) * D,
               "joint4": -(500 - 109) * D, "joint5": 0.0,
               # 开爪 HOME（ID1≈300）：FK 指距扫描定标符号，r=+0.2 → 指距≈60mm
               "r_joint": 0.2, "l_joint": -0.2, "l_in_joint": 0.2,
               "l_out_joint": -0.2, "r_in_joint": -0.2, "r_out_joint": 0.2}


@configclass
class ReplicaSceneCfg(ReachSceneCfg):
    robot: ArticulationCfg = ArticulationCfg(
        prim_path="{ENV_REGEX_NS}/Robot",
        spawn=sim_utils.UsdFileCfg(usd_path=USD),
        init_state=ArticulationCfg.InitialStateCfg(pos=(0.0, 0.0, 0.05), joint_pos=HOME_JOINTS),
        actuators={
            "arm": ImplicitActuatorCfg(joint_names_expr=["joint[1-5]"],
                                       stiffness=100.0, damping=10.0, armature=0.05),
            "gripper": ImplicitActuatorCfg(joint_names_expr=["l_joint", "l_in_joint", "l_out_joint",
                                                              "r_joint", "r_in_joint", "r_out_joint"],
                                           stiffness=100.0, damping=10.0, armature=0.05),
        },
    )
    table = AssetBaseCfg(
        prim_path="/World/Table",
        spawn=sim_utils.CuboidCfg(
            size=(1.2, 1.2, 0.02),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.92, 0.92, 0.90)),
        ),
        init_state=AssetBaseCfg.InitialStateCfg(pos=(0.1, 0.0, 0.0)),
    )
    wall = AssetBaseCfg(
        prim_path="/World/Wall",
        spawn=sim_utils.CuboidCfg(
            size=(2.0, 0.02, 0.8),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.82, 0.78, 0.72)),
        ),
        init_state=AssetBaseCfg.InitialStateCfg(pos=(0.0, 0.65, 0.4)),
    )
    cube = RigidObjectCfg(
        prim_path="{ENV_REGEX_NS}/Cube",
        spawn=sim_utils.CuboidCfg(
            size=(0.03, 0.03, 0.03),
            rigid_props=sim_utils.RigidBodyPropertiesCfg(),
            mass_props=sim_utils.MassPropertiesCfg(mass=0.05),
            collision_props=sim_utils.CollisionPropertiesCfg(),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.85, 0.08, 0.08)),
        ),
        init_state=RigidObjectCfg.InitialStateCfg(pos=(0.13, -0.09, 0.026)),
    )
    ext_cam: CameraCfg = CameraCfg(
        prim_path="/World/ExtCam",
        offset=CameraCfg.OffsetCfg(pos=EXT_POS, rot=lookat_quat(EXT_POS, EXT_TGT), convention="world"),
        spawn=sim_utils.PinholeCameraCfg(focal_length=15.1, focus_distance=400.0,
                                        horizontal_aperture=20.955, clipping_range=(0.05, 20.0)),
        width=848, height=480, data_types=["rgb"],
        renderer_cfg=NewtonWarpRendererCfg(), update_period=0.0,
    )
    third_cam: CameraCfg = CameraCfg(
        prim_path="/World/ThirdCam",
        offset=CameraCfg.OffsetCfg(pos=(0.6, -0.6, 0.5),
                                   rot=lookat_quat((0.6, -0.6, 0.5), (0.1, 0.0, 0.15)),
                                   convention="world"),
        spawn=sim_utils.PinholeCameraCfg(focal_length=24.0, focus_distance=400.0,
                                        horizontal_aperture=20.955, clipping_range=(0.05, 20.0)),
        width=640, height=480, data_types=["rgb"],
        renderer_cfg=NewtonWarpRendererCfg(), update_period=0.0,
    )
    wrist_cam: CameraCfg = CameraCfg(
        prim_path="{ENV_REGEX_NS}/Robot/Geometry/base_link/link1/link2/link3/link4/camera_connet_link/WristCam",
        offset=CameraCfg.OffsetCfg(pos=(0.0, 0.0, 0.04),
                                   rot=lookat_quat((0.0, 0.0, 0.04), (0.12, 0.0, -0.10)),
                                   convention="world"),
        spawn=sim_utils.PinholeCameraCfg(focal_length=15.1, focus_distance=400.0,
                                        horizontal_aperture=20.955, clipping_range=(0.02, 10.0)),
        width=640, height=400, data_types=["rgb"],
        renderer_cfg=NewtonWarpRendererCfg(), update_period=0.0,
    )


@configclass
class ReplicaEnvCfg(ReachEnvCfg):
    scene: ReplicaSceneCfg = ReplicaSceneCfg(num_envs=1, env_spacing=1.0, replicate_physics=True)


with launch_simulation(ReplicaEnvCfg().sim, args_cli):
    cfg = ReplicaEnvCfg()
    cfg.scene.num_envs = 1
    cfg.scene.robot.spawn.usd_path = args_cli.usd
    env = ManagerBasedRLEnv(cfg)
    cam = env.scene["ext_cam"]
    cam3 = env.scene["third_cam"]
    camw = env.scene["wrist_cam"]
    from PIL import Image

    def save_all(i):
        if not args_cli.frames_dir:
            return
        for name, c in (("ext", cam), ("third", cam3), ("wrist", camw)):
            d = os.path.join(args_cli.frames_dir, name)
            os.makedirs(d, exist_ok=True)
            fr = c.data.output["rgb"][0, ..., :3].cpu().numpy().astype("uint8")
            Image.fromarray(fr).save(os.path.join(d, f"f{i:03d}.png"))

    env.reset()
    if args_cli.checkpoint:
        from isaaclab_rl.rsl_rl import RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg, RslRlMLPModelCfg, RslRlVecEnvWrapper
        from isaaclab_rl.rsl_rl.utils import check_rsl_rl_version, create_rsl_rl_runner, handle_deprecated_rsl_rl_cfg

        @configclass
        class AgentCfg(RslRlOnPolicyRunnerCfg):
            num_steps_per_env = 24
            experiment_name = "replica"
            actor = RslRlMLPModelCfg(hidden_dims=[256, 128, 64], activation="elu",
                                     distribution_cfg=RslRlMLPModelCfg.GaussianDistributionCfg(init_std=0.5))
            critic = RslRlMLPModelCfg(hidden_dims=[256, 128, 64], activation="elu")
            algorithm = RslRlPpoAlgorithmCfg(num_learning_epochs=5, num_mini_batches=4,
                                             learning_rate=1e-3, schedule="adaptive", gamma=0.99,
                                             lam=0.95, entropy_coef=0.005, desired_kl=0.01,
                                             max_grad_norm=1.0, value_loss_coef=1.0,
                                             use_clipped_value_loss=True, clip_param=0.2)
        wrapped = RslRlVecEnvWrapper(env)
        runner = create_rsl_rl_runner(wrapped, handle_deprecated_rsl_rl_cfg(AgentCfg(), check_rsl_rl_version()), log_dir=None)
        runner.load(args_cli.checkpoint)
        policy = runner.get_inference_policy(device=env.device)
        obs = wrapped.get_observations()
        for i in range(args_cli.steps):
            obs, _, _, _ = wrapped.step(policy(obs).detach())
            cam.update(env.sim.cfg.dt)
            cam3.update(env.sim.cfg.dt)
            camw.update(env.sim.cfg.dt)
            save_all(i)
    else:
        for i in range(args_cli.steps):
            env.step(torch.zeros(1, env.action_manager.total_action_dim, device=env.device))
            cam.update(env.sim.cfg.dt)
            cam3.update(env.sim.cfg.dt)
            camw.update(env.sim.cfg.dt)
            save_all(i)
    rgb = cam.data.output["rgb"][0, ..., :3].cpu().numpy().astype("uint8")
    from PIL import Image
    Image.fromarray(rgb).save(args_cli.out)
    print("REPLICA_SAVED:", args_cli.out, rgb.shape)
    env.close()
