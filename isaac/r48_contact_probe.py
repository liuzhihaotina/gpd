#!/usr/bin/env python3
"""R-h：脚本「闭爪 + 抬肩」接触级检查（不依赖 Newton 接触力传感器）。

方法：用 URDF 里每个 link 的碰撞几何（box/mesh bbox）在该 link 局部系的外包盒，
     按仿真给出的 body 世界位姿变换到世界系，再与 cube 的 AABB 求最小间距。
     separation ≤ 0 → AABB 相交（可能接触）；> 0 → 一定不接触。

输出：每步每个 link 的 separation(mm) + 渲染帧，供定位「到底谁碰/是否碰」。
"""
import argparse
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
parser.add_argument("--settle", type=int, default=60)
parser.add_argument("--lift_steps", type=int, default=60)
parser.add_argument("--lift_dq2", type=float, default=0.25, help="抬肩：joint2 增量(rad)")
parser.add_argument("--pin-cube", action="store_true", help="把方块精确放到指尖中点下方（公平接触测试）")
parser.add_argument("--pin-offset-z", type=float, default=0.0, help="方块中心相对指尖中点的 z 偏移（m）")
parser.add_argument("--out", default="/root/autodl-tmp/isaac_smoke/contact_probe")
add_launcher_args(parser)
args_cli = parser.parse_args()

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lift_env_cfg import LiftEnvCfg, LiftSceneCfg, GRIP_SIGNS, cube_pos, grasp_pos

import numpy as np
import torch
import isaaclab.sim as sim_utils
from isaaclab.envs import ManagerBasedRLEnv
from isaaclab.sensors import CameraCfg
from isaaclab.utils import configclass
from isaaclab_newton.renderers import NewtonWarpRendererCfg


# ---------- URDF 碰撞几何（link 局部系 AABB） ----------
def stl_bbox(path):
    with open(path, "rb") as f:
        head = f.read(84)
        if len(head) < 84:
            return None
        n = struct.unpack("<I", head[80:84])[0]
        mn = np.full(3, 1e9); mx = np.full(3, -1e9)
        for _ in range(n):
            d = f.read(50)
            if len(d) < 50:
                break
            for k in range(3):
                v = np.array(struct.unpack("<3f", d[12 + k * 12:24 + k * 12]))
                mn = np.minimum(mn, v); mx = np.maximum(mx, v)
    return mn, mx


def load_link_boxes(urdf, pkg):
    root = ET.parse(urdf).getroot()
    out = {}
    for link in root.findall("link"):
        name = link.get("name")
        col = link.find("collision/geometry")
        if col is None:
            continue
        box = col.find("box")
        mesh = col.find("mesh")
        if box is not None:
            h = np.array([float(v) for v in box.get("size").split()]) / 2
            out[name] = (-h, h)
        elif mesh is not None:
            fn = mesh.get("filename").split("armpi_ultra_description/", 1)[-1]
            p = os.path.join(pkg, fn)
            bb = stl_bbox(p) if os.path.exists(p) else None
            if bb:
                out[name] = bb
    return out


BOXES = load_link_boxes(args_cli.urdf, args_cli.pkg)
print(f"[contact] 载入 {len(BOXES)} 个 link 碰撞 AABB: {sorted(BOXES)}")


def world_aabb(center, R, mn, mx):
    """局部 AABB 经旋转后在世界系的 AABB（保守外包）。"""
    corners = np.array([[x, y, z] for x in (mn[0], mx[0]) for y in (mn[1], mx[1]) for z in (mn[2], mx[2])])
    w = corners @ R.T + center
    return w.min(0), w.max(0)


def aabb_gap(a, b):
    """两个 AABB 的最小间距（>0 分离，<0 近似穿透深度）。"""
    d = np.maximum(np.maximum(a[0] - b[1], b[0] - a[1]), 0.0)
    if np.any(d > 0):
        return float(np.linalg.norm(d))
    ov = np.minimum(a[1], b[1]) - np.maximum(a[0], b[0])
    return -float(ov.min())


def lookat(pos, tgt, up=(0.0, 0.0, 1.0)):
    f = np.array(tgt, float) - np.array(pos, float); f /= np.linalg.norm(f)
    y = np.cross(np.array(up, float), f); y /= np.linalg.norm(y)
    z = np.cross(f, y); Rm = np.stack([f, y, z], axis=1)
    tr = Rm[0, 0] + Rm[1, 1] + Rm[2, 2]; s = math.sqrt(tr + 1.0) * 2
    return ((Rm[2, 1] - Rm[1, 2]) / s, (Rm[0, 2] - Rm[2, 0]) / s,
            (Rm[1, 0] - Rm[0, 1]) / s, 0.25 * s)


CP = (0.46, -0.30, 0.26); CT = (0.17, 0.0, 0.03)


@configclass
class ProbeScene(LiftSceneCfg):
    cam: CameraCfg = CameraCfg(
        prim_path="{ENV_REGEX_NS}/ProbeCam",
        offset=CameraCfg.OffsetCfg(pos=CP, rot=lookat(CP, CT), convention="world"),
        spawn=sim_utils.PinholeCameraCfg(focal_length=28.0, focus_distance=400.0,
                                        horizontal_aperture=20.955, clipping_range=(0.02, 10.0)),
        width=848, height=480, data_types=["rgb"],
        renderer_cfg=NewtonWarpRendererCfg(), update_period=0.0)


@configclass
class ProbeEnvCfg(LiftEnvCfg):
    scene: ProbeScene = ProbeScene(num_envs=1, env_spacing=1.0, replicate_physics=True)


POSES = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "grasp_poses.json")))

with launch_simulation(ProbeEnvCfg().sim, args_cli):
    cfg = ProbeEnvCfg()
    cfg.scene.num_envs = 1
    cfg.episode_length_s = 400.0
    cfg.scene.robot.spawn.usd_path = args_cli.usd
    cfg.events.grasp_start = None
    for g in ("arm", "gripper"):
        cfg.scene.robot.actuators[g].stiffness = args_cli.stiffness
    try:
        cfg.scene.cube.spawn.visual_material = sim_utils.PreviewSurfaceCfg(diffuse_color=(0.85, 0.08, 0.08))
    except Exception:
        pass
    env = ManagerBasedRLEnv(cfg)
    robot = env.scene["robot"]
    cube = env.scene["cube"]
    cam = env.scene["cam"]
    jn = list(robot.joint_names)
    jid = {n: i for i, n in enumerate(jn)}
    arm = ["joint1", "joint2", "joint3", "joint4", "joint5"]

    os.makedirs(args_cli.out, exist_ok=True)
    from PIL import Image
    env.reset()
    cube_p = cube.data.root_pos_w.torch[0].cpu().numpy()
    cube_aabb = (cube_p - 0.015, cube_p + 0.015)

    q_down = np.array(POSES["down"], float)
    rows = []

    def set_targets(q_arm, grip):
        tgt = robot.data.joint_pos_target.torch.clone()
        for a, v in zip(arm, q_arm):
            tgt[0, jid[a]] = float(v)
        for g, s in GRIP_SIGNS.items():
            tgt[0, jid[g]] = s * grip
        robot.set_joint_position_target_index(target=tgt, joint_ids=list(range(len(jn))))

    def measure(tag, k):
        bp = robot.data.body_pos_w.torch[0].cpu().numpy()
        bq = robot.data.body_quat_w.torch[0].cpu().numpy()
        worst = {}
        for bi, bname in enumerate(robot.body_names):
            if bname not in BOXES:
                continue
            w, x, y, z = bq[bi]
            R = np.array([
                [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
            mn, mx = BOXES[bname]
            wa = world_aabb(bp[bi], R, mn, mx)
            worst[bname] = round(aabb_gap(wa, cube_aabb) * 1000, 2)
        nearest = min(worst.items(), key=lambda kv: kv[1])
        rows.append({"step": k, "phase": tag, "cube": [round(float(v), 4) for v in cube_p],
                     "gaps_mm": worst, "nearest": nearest[0], "nearest_mm": nearest[1],
                     "cube_z": round(float(cube.data.root_pos_w.torch[0, 2]), 4)})
        return nearest

    k = 0
    # 1) 到位（下位形，开爪）
    q = q_down.copy()
    for _ in range(args_cli.settle // 3):
        set_targets(q, 1.1); robot.write_data_to_sim(); env.sim.step(); robot.update(env.sim.cfg.dt)
        k += 1
    if args_cli.pin_cube:
        li = robot.find_bodies("l_out_link")[0][0]
        ri = robot.find_bodies("r_out_link")[0][0]
        tip = (robot.data.body_pos_w.torch[0, li] + robot.data.body_pos_w.torch[0, ri]) * 0.5
        cp = tip.clone()
        cp[2] = torch.clamp(cp[2] + args_cli.pin_offset_z, min=0.015)
        root = torch.cat([cp.unsqueeze(0),
                          torch.tensor([[1.0, 0, 0, 0]], device=env.device),
                          torch.zeros(1, 6, device=env.device)], 1)
        cube.write_root_state_to_sim(root)
        for _ in range(20):
            robot.write_data_to_sim(); env.sim.step(); robot.update(env.sim.cfg.dt)
        cube_p = cube.data.root_pos_w.torch[0].cpu().numpy()
        cube_aabb = (cube_p - 0.015, cube_p + 0.015)
        print(f"[contact] pinned cube at {np.round(cube_p,4)} (tipmid was {np.round(tip.cpu().numpy(),4)})")
    measure("approach", k)
    # 2) 闭爪并稳定
    for _ in range(args_cli.settle):
        set_targets(q, args_cli.close_r); robot.write_data_to_sim(); env.sim.step(); robot.update(env.sim.cfg.dt)
        k += 1
        if k % 10 == 0:
            measure("close", k)
    cam.update(env.sim.cfg.dt)
    Image.fromarray(cam.data.output["rgb"][0, ..., :3].cpu().numpy().astype("uint8")).save(
        os.path.join(args_cli.out, "closed.png"))
    # 3) 抬肩
    for i in range(args_cli.lift_steps):
        q[1] += args_cli.lift_dq2 / args_cli.lift_steps
        set_targets(q, args_cli.close_r); robot.write_data_to_sim(); env.sim.step(); robot.update(env.sim.cfg.dt)
        k += 1
        if k % 10 == 0:
            measure("lift", k)
            cam.update(env.sim.cfg.dt)
            Image.fromarray(cam.data.output["rgb"][0, ..., :3].cpu().numpy().astype("uint8")).save(
                os.path.join(args_cli.out, f"lift_{i:03d}.png"))
    json.dump({"stiffness": args_cli.stiffness, "close_r": args_cli.close_r,
               "cube0": [round(float(v), 4) for v in cube_p], "rows": rows},
              open(os.path.join(args_cli.out, "contact.json"), "w"), indent=1)
    for r in rows[-6:]:
        print(f"[{r['phase']:8s} step{r['step']:4d}] nearest={r['nearest']:14s} gap={r['nearest_mm']:7.2f}mm cube_z={r['cube_z']}")
    allmin = min(min(r["gaps_mm"].values()) for r in rows)
    print(f"CONTACT_PROBE stiffness={args_cli.stiffness} min_gap_all={allmin:.2f}mm "
          f"{'CONTACT' if allmin <= 1.0 else 'NO_CONTACT'} -> {args_cli.out}")
    env.close()
