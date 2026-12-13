#!/usr/bin/env python3
"""R-b：折叠位形「命令 vs 实际」overlay。

做法：fix3 资产 + 单环境，把臂折叠到指定位形（默认 HOME 折叠/近折叠），
逐步把 r_joint 从开扫到闭，每步记录 (命令值, 实际关节角, 指尖距, 指尖位置)，
并把「命令位形」与「实际位形」各渲一帧叠加成差异图。

用法：
  uv run isaaclab -p r41_fold_cmd_vs_actual.py --usd <fix3_tex.usdc> --q 0.0,0.35,-1.3,-1.6,0.0
"""
import argparse
import math
import os
import sys

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
parser.add_argument("--usd", default="/root/autodl-tmp/isaac_smoke/assets/armpi_ultra_fix3_tex.usdc")
parser.add_argument("--q", default="0.0,0.35,-1.30,-1.60,0.0", help="joint1..5 折叠位形")
parser.add_argument("--outdir", default="/root/autodl-tmp/isaac_smoke/frames_fold")
parser.add_argument("--sweep", default="-0.9,0.9", help="r_joint 扫描范围")
parser.add_argument("--steps", type=int, default=11)
add_launcher_args(parser)
args_cli = parser.parse_args()

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lift_env_cfg import LiftEnvCfg, LiftSceneCfg, GRIP_SIGNS

import numpy as np
import torch
import isaaclab.sim as sim_utils
from isaaclab.assets import RigidObjectCfg
from isaaclab.envs import ManagerBasedRLEnv
from isaaclab.sensors import CameraCfg
from isaaclab.utils import configclass
from isaaclab_newton.renderers import NewtonWarpRendererCfg

GRIP = list(GRIP_SIGNS.keys())


def lookat(pos, tgt, up=(0.0, 0.0, 1.0)):
    f = np.array(tgt, float) - np.array(pos, float); f /= np.linalg.norm(f)
    y = np.cross(np.array(up, float), f); y /= np.linalg.norm(y)
    z = np.cross(f, y); Rm = np.stack([f, y, z], axis=1)
    tr = Rm[0, 0] + Rm[1, 1] + Rm[2, 2]; s = math.sqrt(tr + 1.0) * 2
    return ((Rm[2, 1] - Rm[1, 2]) / s, (Rm[0, 2] - Rm[2, 0]) / s,
            (Rm[1, 0] - Rm[0, 1]) / s, 0.25 * s)


CAM_POS = (0.42, -0.30, 0.26)
CAM_TGT = (0.15, 0.0, 0.12)


@configclass
class FoldScene(LiftSceneCfg):
    cube: RigidObjectCfg = RigidObjectCfg(
        prim_path="{ENV_REGEX_NS}/Cube",
        spawn=sim_utils.CuboidCfg(
            size=(0.03, 0.03, 0.03),
            rigid_props=sim_utils.RigidBodyPropertiesCfg(),
            mass_props=sim_utils.MassPropertiesCfg(mass=0.05),
            collision_props=sim_utils.CollisionPropertiesCfg(),
        ),
        init_state=RigidObjectCfg.InitialStateCfg(pos=(5.0, 5.0, 0.015)),  # 移出画面
    )
    cam: CameraCfg = CameraCfg(
        prim_path="{ENV_REGEX_NS}/FoldCam",
        offset=CameraCfg.OffsetCfg(pos=CAM_POS, rot=lookat(CAM_POS, CAM_TGT), convention="world"),
        spawn=sim_utils.PinholeCameraCfg(focal_length=35.0, focus_distance=400.0,
                                        horizontal_aperture=20.955, clipping_range=(0.02, 10.0)),
        width=848, height=480, data_types=["rgb"],
        renderer_cfg=NewtonWarpRendererCfg(), update_period=0.0)


@configclass
class FoldEnvCfg(LiftEnvCfg):
    scene: FoldScene = FoldScene(num_envs=1, env_spacing=1.0, replicate_physics=True)


with launch_simulation(FoldEnvCfg().sim, args_cli):
    cfg = FoldEnvCfg()
    cfg.scene.num_envs = 1
    cfg.episode_length_s = 200.0
    cfg.scene.robot.spawn.usd_path = args_cli.usd
    env = ManagerBasedRLEnv(cfg)
    robot = env.scene["robot"]
    cam = env.scene["cam"]
    jn = list(robot.joint_names)
    jid = {n: i for i, n in enumerate(jn)}
    q_fold = [float(v) for v in args_cli.q.split(",")]
    arm = ["joint1", "joint2", "joint3", "joint4", "joint5"]

    from PIL import Image
    os.makedirs(args_cli.outdir, exist_ok=True)
    env.reset()

    lo, hi = [float(v) for v in args_cli.sweep.split(",")]
    rows = []
    for k in range(args_cli.steps):
        cmd = lo + (hi - lo) * k / (args_cli.steps - 1)
        tgt = robot.data.joint_pos_target.torch.clone()
        for a, v in zip(arm, q_fold):
            tgt[0, jid[a]] = v
        for g, s in GRIP_SIGNS.items():
            tgt[0, jid[g]] = s * cmd
        robot.set_joint_position_target_index(target=tgt, joint_ids=list(range(len(jn))))
        for _ in range(120):  # 充分收敛
            robot.write_data_to_sim()
            env.sim.step()
            robot.update(env.sim.cfg.dt)
        cam.update(env.sim.cfg.dt)
        actual = {n: round(float(robot.data.joint_pos.torch[0, jid[n]]), 4) for n in jn}
        lo_i = robot.find_bodies("l_out_link")[0][0]
        ro_i = robot.find_bodies("r_out_link")[0][0]
        lp = robot.data.body_pos_w.torch[0, lo_i].cpu().numpy()
        rp = robot.data.body_pos_w.torch[0, ro_i].cpu().numpy()
        rows.append({"cmd_r": round(cmd, 4), "actual": actual,
                     "tip_gap_mm": round(float(np.linalg.norm(lp - rp)) * 1000, 1),
                     "err_r": round(actual["r_joint"] - cmd, 4),
                     "l_tip": [round(float(v), 4) for v in lp],
                     "r_tip": [round(float(v), 4) for v in rp]})
        fr = cam.data.output["rgb"][0, ..., :3].cpu().numpy().astype("uint8")
        Image.fromarray(fr).save(os.path.join(args_cli.outdir, f"cmd_{cmd:+.2f}.png"))

    import json
    json.dump({"q_fold": q_fold,
               "grip_signs": GRIP_SIGNS,
               "rows": rows},
              open(os.path.join(args_cli.outdir, "fold_report.json"), "w"), indent=1)
    for r in rows:
        print(f"cmd={r['cmd_r']:+.2f} actual_r={r['actual']['r_joint']:+.4f} err={r['err_r']:+.4f} "
              f"gap={r['tip_gap_mm']:6.1f}mm")
    print("FOLD_DONE", args_cli.outdir)
    env.close()
