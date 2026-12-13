#!/usr/bin/env python3
"""云侧 T2：渲染吞吐基准——N env × 3 相机（Warp），零动作 step，测 fps 与显存峰值。

用法：uv run isaaclab -p .../r35_bench_render.py --num_envs 256 --steps 120
"""
import argparse
import math
import os
import sys
import time

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
parser.add_argument("--num_envs", type=int, default=256)
parser.add_argument("--steps", type=int, default=120)
parser.add_argument("--usd", default="/root/autodl-tmp/isaac_smoke/assets/armpi_ultra_tex.usdc")
add_launcher_args(parser)
args_cli = parser.parse_args()

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from reach_env_cfg import ReachEnvCfg, ReachSceneCfg

import torch
import isaaclab.sim as sim_utils
from isaaclab.assets import AssetBaseCfg, RigidObjectCfg
from isaaclab.envs import ManagerBasedRLEnv
from isaaclab.sensors import CameraCfg
from isaaclab.utils import configclass
from isaaclab_newton.renderers import NewtonWarpRendererCfg


def lookat(pos, tgt, up=(0.0, 0.0, 1.0)):
    import numpy as np
    f = np.array(tgt, float) - np.array(pos, float); f /= np.linalg.norm(f)
    y = np.cross(np.array(up, float), f); y /= np.linalg.norm(y)
    z = np.cross(f, y); Rm = np.stack([f, y, z], axis=1)
    tr = Rm[0, 0] + Rm[1, 1] + Rm[2, 2]; s = math.sqrt(tr + 1.0) * 2
    return ((Rm[2, 1] - Rm[1, 2]) / s, (Rm[0, 2] - Rm[2, 0]) / s,
            (Rm[1, 0] - Rm[0, 1]) / s, 0.25 * s)


def cam(name, pos, tgt, w, h, focal):
    return CameraCfg(
        prim_path=name,
        offset=CameraCfg.OffsetCfg(pos=pos, rot=lookat(pos, tgt), convention="world"),
        spawn=sim_utils.PinholeCameraCfg(focal_length=focal, focus_distance=400.0,
                                        horizontal_aperture=20.955, clipping_range=(0.05, 20.0)),
        width=w, height=h, data_types=["rgb"],
        renderer_cfg=NewtonWarpRendererCfg(), update_period=0.0,
    )


@configclass
class BenchScene(ReachSceneCfg):
    table = AssetBaseCfg(prim_path="/World/Table",
                         spawn=sim_utils.CuboidCfg(size=(1.2, 1.2, 0.02),
                               visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.92, 0.92, 0.90))),
                         init_state=AssetBaseCfg.InitialStateCfg(pos=(0.1, 0.0, 0.0)))
    cube = RigidObjectCfg(prim_path="{ENV_REGEX_NS}/Cube",
                          spawn=sim_utils.CuboidCfg(size=(0.03, 0.03, 0.03),
                                rigid_props=sim_utils.RigidBodyPropertiesCfg(),
                                mass_props=sim_utils.MassPropertiesCfg(mass=0.05),
                                collision_props=sim_utils.CollisionPropertiesCfg(),
                                visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.85, 0.08, 0.08))),
                          init_state=RigidObjectCfg.InitialStateCfg(pos=(0.15, -0.06, 0.026)))
    ext_cam: CameraCfg = cam("{ENV_REGEX_NS}/ExtCam", (0.28, -0.34, 0.13), (0.06, -0.02, 0.10), 848, 480, 15.1)
    third_cam: CameraCfg = cam("{ENV_REGEX_NS}/ThirdCam", (0.6, -0.6, 0.5), (0.1, 0.0, 0.15), 640, 480, 24.0)
    wrist_cam: CameraCfg = cam("{ENV_REGEX_NS}/Robot/Geometry/base_link/link1/link2/link3/link4/camera_connet_link/WristCam",
                               (0.0, 0.0, 0.04), (0.12, 0.0, -0.10), 640, 400, 15.1)


@configclass
class BenchEnvCfg(ReachEnvCfg):
    scene: BenchScene = BenchScene(num_envs=256, env_spacing=0.6, replicate_physics=True)

    def __post_init__(self):
        super().__post_init__()
        self.scene.num_envs = args_cli.num_envs
        self.episode_length_s = 1000.0


with launch_simulation(BenchEnvCfg().sim, args_cli):
    cfg = BenchEnvCfg()
    cfg.scene.robot.spawn.usd_path = args_cli.usd
    env = ManagerBasedRLEnv(cfg)
    cams = [env.scene["ext_cam"], env.scene["third_cam"], env.scene["wrist_cam"]]
    env.reset()
    zero = torch.zeros(env.num_envs, env.action_manager.total_action_dim, device=env.device)
    for _ in range(10):
        env.step(zero)
        for c in cams:
            c.update(env.sim.cfg.dt)
    torch.cuda.synchronize()
    torch.cuda.reset_peak_memory_stats()
    t0 = time.time()
    for _ in range(args_cli.steps):
        env.step(zero)
        for c in cams:
            c.update(env.sim.cfg.dt)
    torch.cuda.synchronize()
    dt = time.time() - t0
    fps = args_cli.steps / dt
    peak = torch.cuda.max_memory_allocated() / 1e9
    print(f"BENCH num_envs={args_cli.num_envs} cams=3 steps={args_cli.steps} "
          f"wall={dt:.2f}s fps={fps:.1f} env_steps_per_s={fps*args_cli.num_envs:.0f} peak_vram_GB={peak:.2f}")
    env.close()
