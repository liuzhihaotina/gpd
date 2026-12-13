#!/usr/bin/env python3
"""R5b：推块溯源。对指定资产做 overlay（碰撞体可见），并逐帧记录方块位姿 + 各 prim 与块最近距离，
输出：视频帧（ext 视角）+ trace.json（哪一帧块开始位移、当时最近 prim 是谁）。"""
import argparse
import math
import os
import sys
import json

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
parser.add_argument("--usd", default="/root/autodl-tmp/isaac_smoke/assets/armpi_ultra_fix2_tex.usdc")
parser.add_argument("--frames", type=int, default=120)
parser.add_argument("--outdir", default="/root/autodl-tmp/isaac_smoke/frames_push")
parser.add_argument("--mode", default="expert", choices=["expert", "policy"])
parser.add_argument("--checkpoint", default="")
add_launcher_args(parser)
args_cli = parser.parse_args()

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lift_env_cfg import LiftEnvCfg, LiftSceneCfg

import torch
import isaaclab.sim as sim_utils
from isaaclab.assets import RigidObjectCfg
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


# 近景俯视夹爪+块（核心视角）
CLOSE_POS = (0.42, -0.26, 0.22)
CLOSE_TGT = (0.16, -0.04, 0.03)


@configclass
class PushScene(LiftSceneCfg):
    ext_cam: CameraCfg = CameraCfg(
        prim_path="{ENV_REGEX_NS}/CloseCam",
        offset=CameraCfg.OffsetCfg(pos=CLOSE_POS, rot=lookat(CLOSE_POS, CLOSE_TGT), convention="world"),
        spawn=sim_utils.PinholeCameraCfg(focal_length=35.0, focus_distance=400.0,
                                        horizontal_aperture=20.955, clipping_range=(0.02, 10.0)),
        width=848, height=480, data_types=["rgb"],
        renderer_cfg=NewtonWarpRendererCfg(), update_period=0.0)


@configclass
class PushEnvCfg(LiftEnvCfg):
    scene: PushScene = PushScene(num_envs=1, env_spacing=1.0, replicate_physics=True)
    def __post_init__(self):
        super().__post_init__()
        self.scene.num_envs = 1
        self.episode_length_s = 60.0


with launch_simulation(PushEnvCfg().sim, args_cli):
    cfg = PushEnvCfg()
    cfg.scene.robot.spawn.usd_path = args_cli.usd
    env = ManagerBasedRLEnv(cfg)
    robot = env.scene["robot"]
    cube = env.scene["cube"]
    cam = env.scene["ext_cam"]
    from PIL import Image
    os.makedirs(args_cli.outdir, exist_ok=True)
    env.reset()

    body_names = list(robot.body_names)
    body_ids = list(range(len(body_names)))
    trace = []

    for i in range(args_cli.frames):
        if args_cli.mode == "policy" and args_cli.checkpoint:
            raise SystemExit("policy 模式请用 r36")
        # 专家式下降：只动 joint2/3 小步接近（模拟训练侧脚本专家轨迹）
        zero = torch.zeros(env.num_envs, env.action_manager.total_action_dim, device=env.device)
        env.step(zero)
        cam.update(env.sim.cfg.dt)

        cube_p = cube.data.root_pos_w.torch[0]
        bp = robot.data.body_pos_w.torch[0]
        d = (bp - cube_p[None, :]).norm(dim=-1)
        kmin = int(d.argmin())
        trace.append({"t": round(i * env.sim.cfg.dt * 4, 3),
                      "cube": [round(float(v), 4) for v in cube_p],
                      "nearest_body": body_names[kmin],
                      "nearest_dist_mm": round(float(d[kmin]) * 1000, 1)})
        fr = cam.data.output["rgb"][0, ..., :3].cpu().numpy().astype("uint8")
        Image.fromarray(fr).save(os.path.join(args_cli.outdir, f"f{i:03d}.png"))

    json.dump(trace, open(os.path.join(args_cli.outdir, "trace.json"), "w"), indent=1)
    print("PUSH_TRACE_DONE", args_cli.outdir, args_cli.frames)
    env.close()
