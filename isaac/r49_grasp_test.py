#!/usr/bin/env python3
"""R-h2：把指尖中点精确降到方块中心（复用 34 的 FK + 数值 DLS），再闭爪 + 抬肩。

目的：排除"没对上"的干扰，直接回答「这套垫面 + 碰撞 + 求解器到底能不能夹住 30mm 块」。
输出：每步碰撞盒间距（谁碰谁）、cube_z 曲线、渲染帧。
"""
import argparse
import importlib.util
import json
import math
import os
import struct
import sys
import xml.etree.ElementTree as ET

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
parser.add_argument("--usd", default="/root/autodl-tmp/isaac_smoke/assets/usd_fix3/armpi_ultra_fix3/armpi_ultra_fix3.usda")
parser.add_argument("--urdf", default="/root/autodl-tmp/isaac_smoke/assets/armpi_ultra_clean.urdf")
parser.add_argument("--pkg", default="/root/autodl-tmp/isaac_smoke/assets/armpi_ultra_description")
parser.add_argument("--stiffness", type=float, default=100.0)
parser.add_argument("--close_r", type=float, default=0.32)
parser.add_argument("--target_z", type=float, default=0.015)
parser.add_argument("--cube_x", type=float, default=0.15)
parser.add_argument("--cube_y", type=float, default=0.0)
parser.add_argument("--cube_mu", type=float, default=0.9)
parser.add_argument("--out", default="/root/autodl-tmp/isaac_smoke/cp_grasp")
add_launcher_args(parser)
args_cli = parser.parse_args()

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from lift_env_cfg import LiftEnvCfg, LiftSceneCfg, GRIP_SIGNS

import numpy as np
import torch
import isaaclab.sim as sim_utils
from isaaclab.envs import ManagerBasedRLEnv
from isaaclab.sensors import CameraCfg
from isaaclab.utils import configclass
from isaaclab_newton.renderers import NewtonWarpRendererCfg

spec = importlib.util.spec_from_file_location("s34", os.path.join(HERE, "34_solve_grasp_poses.py"))
s34 = importlib.util.module_from_spec(spec); spec.loader.exec_module(s34)
FK = s34.FK()
POSES = json.load(open(os.path.join(HERE, "grasp_poses.json")))


def stl_bbox(path):
    with open(path, "rb") as f:
        h = f.read(84)
        if len(h) < 84:
            return None
        n = struct.unpack("<I", h[80:84])[0]
        mn = np.full(3, 1e9); mx = np.full(3, -1e9)
        for _ in range(n):
            d = f.read(50)
            if len(d) < 50:
                break
            for k in range(3):
                v = np.array(struct.unpack("<3f", d[12 + k * 12:24 + k * 12]))
                mn = np.minimum(mn, v); mx = np.maximum(mx, v)
    return mn, mx


def load_boxes(urdf, pkg):
    root = ET.parse(urdf).getroot(); out = {}
    for link in root.findall("link"):
        name = link.get("name"); col = link.find("collision/geometry")
        if col is None:
            continue
        box, mesh = col.find("box"), col.find("mesh")
        if box is not None:
            h = np.array([float(v) for v in box.get("size").split()]) / 2
            out[name] = (-h, h)
        elif mesh is not None:
            fn = mesh.get("filename").split("armpi_ultra_description/", 1)[-1]
            p = os.path.join(pkg, fn); bb = stl_bbox(p) if os.path.exists(p) else None
            if bb:
                out[name] = bb
    return out


BOXES = load_boxes(args_cli.urdf, args_cli.pkg)


def world_aabb(c, R, mn, mx):
    corners = np.array([[x, y, z] for x in (mn[0], mx[0]) for y in (mn[1], mx[1]) for z in (mn[2], mx[2])])
    w = corners @ R.T + c
    return w.min(0), w.max(0)


def gap(a, b):
    d = np.maximum(np.maximum(a[0] - b[1], b[0] - a[1]), 0.0)
    if np.any(d > 0):
        return float(np.linalg.norm(d))
    return float(-(np.minimum(a[1], b[1]) - np.maximum(a[0], b[0])).min())


def lookat(pos, tgt, up=(0, 0, 1)):
    f = np.array(tgt, float) - np.array(pos, float); f /= np.linalg.norm(f)
    y = np.cross(np.array(up, float), f); y /= np.linalg.norm(y); z = np.cross(f, y)
    R = np.stack([f, y, z], axis=1); tr = R[0, 0] + R[1, 1] + R[2, 2]; s = math.sqrt(tr + 1) * 2
    return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)


CP = (0.46, -0.30, 0.26); CT = (0.18, 0.0, 0.03)


@configclass
class S(LiftSceneCfg):
    cam: CameraCfg = CameraCfg(
        prim_path="{ENV_REGEX_NS}/ProbeCam",
        offset=CameraCfg.OffsetCfg(pos=CP, rot=lookat(CP, CT), convention="world"),
        spawn=sim_utils.PinholeCameraCfg(focal_length=28.0, focus_distance=400.0,
                                        horizontal_aperture=20.955, clipping_range=(0.02, 10.0)),
        width=848, height=480, data_types=["rgb"],
        renderer_cfg=NewtonWarpRendererCfg(), update_period=0.0)
    top_cam: CameraCfg = CameraCfg(
        prim_path="{ENV_REGEX_NS}/TopCam",
        offset=CameraCfg.OffsetCfg(pos=(0.19, 0.0, 0.42),
                                   rot=lookat((0.19, 0.0, 0.42), (0.19, 0.0, 0.0)), convention="world"),
        spawn=sim_utils.PinholeCameraCfg(focal_length=18.0, focus_distance=400.0,
                                        horizontal_aperture=20.955, clipping_range=(0.02, 5.0)),
        width=640, height=640, data_types=["rgb"],
        renderer_cfg=NewtonWarpRendererCfg(), update_period=0.0)


@configclass
class C(LiftEnvCfg):
    scene: S = S(num_envs=1, env_spacing=1.0, replicate_physics=True)


with launch_simulation(C().sim, args_cli):
    cfg = C(); cfg.scene.num_envs = 1; cfg.episode_length_s = 400.0
    cfg.scene.robot.spawn.usd_path = args_cli.usd
    cfg.events.grasp_start = None
    for g in ("arm", "gripper"):
        cfg.scene.robot.actuators[g].stiffness = args_cli.stiffness
        cfg.scene.robot.actuators[g].damping = max(10.0, args_cli.stiffness * 0.1)
    try:
        cfg.scene.cube.spawn.visual_material = sim_utils.PreviewSurfaceCfg(diffuse_color=(0.85, 0.08, 0.08))
    except Exception:
        pass
    try:
        cfg.scene.cube.spawn.physics_material = sim_utils.RigidBodyMaterialCfg(
            static_friction=args_cli.cube_mu, dynamic_friction=args_cli.cube_mu)
    except Exception as _e:
        print("[grasp] friction override failed", _e)
    env = ManagerBasedRLEnv(cfg)
    robot, cube, cam = env.scene["robot"], env.scene["cube"], env.scene["cam"]
    tcam = env.scene["top_cam"]
    jn = list(robot.joint_names); jid = {n: i for i, n in enumerate(jn)}
    arm = ["joint1", "joint2", "joint3", "joint4", "joint5"]
    os.makedirs(args_cli.out, exist_ok=True)
    from PIL import Image
    env.reset()

    # 方块固定在 (0.15, 0)
    cp = torch.tensor([[args_cli.cube_x, args_cli.cube_y, 0.015]], device=env.device)
    cube.write_root_state_to_sim(torch.cat([cp, torch.tensor([[1., 0, 0, 0]], device=env.device),
                                            torch.zeros(1, 6, device=env.device)], 1))
    cube_p = cube.data.root_pos_w.torch[0].cpu().numpy()
    cube_aabb = (cube_p - 0.015, cube_p + 0.015)

    def setq(q_arm, grip, n=1):
        tgt = robot.data.joint_pos_target.torch.clone()
        for a, v in zip(arm, q_arm):
            tgt[0, jid[a]] = float(v)
        for g, s in GRIP_SIGNS.items():
            tgt[0, jid[g]] = s * grip
        robot.set_joint_position_target_index(target=tgt, joint_ids=list(range(len(jn))))
        for _ in range(n):
            robot.write_data_to_sim(); env.sim.step(); robot.update(env.sim.cfg.dt)

    # ---- FK DLS：把 tipmid 解到 (0.15, 0, target_z) ----
    q = np.array(POSES["down"], float)
    tgt_p = np.array([args_cli.cube_x, args_cli.cube_y, args_cli.target_z])
    for it in range(60):
        tip = np.array(FK.tip(q.tolist(), 0.32))
        err = tgt_p - tip
        if np.linalg.norm(err) < 0.002:
            break
        J = np.zeros((3, 5))
        for k in range(5):
            qp = q.copy(); qp[k] += 4e-3
            J[:, k] = (np.array(FK.tip(qp.tolist(), 0.32)) - tip) / 4e-3
        dq = J.T @ np.linalg.solve(J @ J.T + 1e-3 * np.eye(3), err)
        q = np.clip(q + np.clip(dq, -0.12, 0.12), -2.09, 2.09)
    print(f"[grasp] FK 目标 {np.round(tgt_p,4)} -> q={np.round(q,3)}  FK_tip={np.round(np.array(FK.tip(q.tolist(),0.32)),4)}")

    setq(q, 1.1, 40)                     # 到位，开爪
    rows = []

    def measure(tag):
        bp = robot.data.body_pos_w.torch[0].cpu().numpy()
        bq = robot.data.body_quat_w.torch[0].cpu().numpy()
        g = {}
        for bi, b in enumerate(robot.body_names):
            if b not in BOXES:
                continue
            w, x, y, z = bq[bi]
            R = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                          [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                          [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
            g[b] = round(gap(world_aabb(bp[bi], R, *BOXES[b]), cube_aabb) * 1000, 2)
        near = min(g.items(), key=lambda kv: kv[1])
        rows.append({"phase": tag, "gaps": g, "nearest": near[0], "nearest_mm": near[1],
                     "cube_z": round(float(cube.data.root_pos_w.torch[0, 2]), 4)})
        return near

    measure("approach")
    for i in range(3):
        setq(q, args_cli.close_r, 20); measure(f"close{i}")
    setq(q, args_cli.close_r, 20)
    cam.update(env.sim.cfg.dt); tcam.update(env.sim.cfg.dt)
    Image.fromarray(cam.data.output["rgb"][0, ..., :3].cpu().numpy().astype("uint8")).save(os.path.join(args_cli.out, "closed.png"))
    Image.fromarray(tcam.data.output["rgb"][0, ..., :3].cpu().numpy().astype("uint8")).save(os.path.join(args_cli.out, "closed_top.png"))
    # ---- 抬肩 ----
    for i in range(60):
        q[1] += 0.25 / 60
        setq(q, args_cli.close_r, 1)
        if i % 10 == 0:
            measure(f"lift{i}")
            cam.update(env.sim.cfg.dt); tcam.update(env.sim.cfg.dt)
            Image.fromarray(cam.data.output["rgb"][0, ..., :3].cpu().numpy().astype("uint8")).save(
                os.path.join(args_cli.out, f"lift_{i:03d}.png"))
            Image.fromarray(tcam.data.output["rgb"][0, ..., :3].cpu().numpy().astype("uint8")).save(
                os.path.join(args_cli.out, f"lift_{i:03d}_top.png"))
    json.dump({"q": q.tolist(), "stiffness": args_cli.stiffness, "rows": rows},
              open(os.path.join(args_cli.out, "grasp.json"), "w"), indent=1)
    for r in rows:
        print(f"[{r['phase']:8s}] nearest={r['nearest']:14s} {r['nearest_mm']:7.2f}mm  cube_z={r['cube_z']}")
    mn = min(min(r["gaps"].values()) for r in rows)
    zmax = max(r["cube_z"] for r in rows)
    print(f"GRASP_TEST stiffness={args_cli.stiffness} min_gap={mn:.2f}mm cube_z_max={zmax:.4f} "
          f"{'GRASPED' if zmax > 0.035 else 'NOT_GRASPED'}")
    env.close()
