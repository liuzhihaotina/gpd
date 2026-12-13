#!/usr/bin/env python3
"""阶段 2 前置/路线 A：IK 脚本专家验证 sim 内物理可抓性 + 产示范。

 phases: open → 移到方块上方 → 开爪下降到块心 → 闭爪 → 抬升
 数值 Jacobian（FK 扰动）+ DLS。单环境准静态。
 用法：uv run --frozen isaaclab -p .../33_expert_lift.py
"""
import argparse
import sys
from pathlib import Path
import torch

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
parser.add_argument("--cube_x", type=float, default=0.15)
parser.add_argument("--cube_y", type=float, default=0.0)
parser.add_argument("--cube_size", type=float, default=0.03)
parser.add_argument("--open", type=float, default=1.1)
parser.add_argument("--off_x", type=float, default=0.0)
parser.add_argument("--off_z", type=float, default=0.025)
parser.add_argument("--usd", default=None)
parser.add_argument("--outdir", default="/root/autodl-tmp/isaac_smoke/frames_push")
parser.add_argument("--no-frames", action="store_true")
add_launcher_args(parser)
args_cli = parser.parse_args()

sys.path.insert(0, "/root/autodl-tmp/isaac_smoke/assets")
from lift_env_cfg import LiftEnvCfg, LiftSceneCfg, cube_pos, GRIP_SIGNS
import lift_env_cfg as _L
def grasp_pos(env):
    robot = env.scene["robot"]
    lo = robot.find_bodies("l_out_link")[0][0]
    ro = robot.find_bodies("r_out_link")[0][0]
    mid = (robot.data.body_pos_w.torch[:, lo] + robot.data.body_pos_w.torch[:, ro]) * 0.5
    return mid - torch.tensor([args_cli.off_x, 0.0, args_cli.off_z], device=mid.device)
from isaaclab_newton.sim.schemas import NewtonArticulationCfg

from isaaclab.envs import ManagerBasedRLEnv

ARM = ["joint1", "joint2", "joint3", "joint4", "joint5"]


def set_gripper(robot, val, ids):
    tgt = robot.data.joint_pos_target.torch.clone()
    for j, s in GRIP_SIGNS.items():
        tgt[:, ids[j]] = s * val
    robot.set_joint_position_target_index(target=tgt, joint_ids=list(ids.values()))


TRACE = []
_CAM = [None]
_FRAME_I = [0]
_NEED = [False]

def _record(env):
    if not _NEED[0]:
        return
    cube = env.scene["cube"]
    robot = env.scene["robot"]
    cp = cube.data.root_pos_w.torch[0]
    bp = robot.data.body_pos_w.torch[0]
    d = (bp - cp[None, :]).norm(dim=-1)
    k = int(d.argmin())
    try:
        lo = robot.data.body_pos_w.torch[0, robot.find_bodies("l_out_link")[0][0]]
        ro = robot.data.body_pos_w.torch[0, robot.find_bodies("r_out_link")[0][0]]
        gap = float((lo - ro).norm()) * 1000
        rj = float(robot.data.joint_pos.torch[0, robot.joint_names.index("r_joint")])
    except Exception:
        gap, rj = -1.0, 0.0
    TRACE.append({"phase": _FRAME_I[0], "cube": [round(float(v), 4) for v in cp],
                  "nearest": robot.body_names[k], "dist_mm": round(float(d[k]) * 1000, 1),
                  "tip_gap_mm": round(gap, 1), "r_joint": round(rj, 4)})
    cam = _CAM[0]
    if cam is not None and not args_cli.no_frames:
        import os
        from PIL import Image
        cam.update(env.sim.cfg.dt)
        os.makedirs(args_cli.outdir, exist_ok=True)
        fr = cam.data.output["rgb"][0, ..., :3].cpu().numpy().astype("uint8")
        Image.fromarray(fr).save(os.path.join(args_cli.outdir, f"f{_FRAME_I[0]:04d}.png"))
    _FRAME_I[0] += 1


def step_n(env, robot, n):
    for _ in range(n):
        robot.write_data_to_sim()
        env.sim.step()
        robot.update(env.sim.cfg.dt)
        _record(env)


def tip_fk(env, robot, q, ids):
    all_ids = list(ids.values())
    robot.write_joint_position_to_sim_index(position=q, joint_ids=all_ids)
    robot.set_joint_position_target_index(target=q, joint_ids=all_ids)
    step_n(env, robot, 3)
    return grasp_pos(env).clone()


def ik_move(env, robot, ids, target, iters=60, eps=1e-3):
    arm_ids = [ids[j] for j in ARM]
    q = robot.data.joint_pos.torch.clone()
    for it in range(iters):
        p0 = tip_fk(env, robot, q, ids)
        err = (target - p0)[0]
        if err.norm().item() < 0.004:
            break
        J = torch.zeros(3, 5, device=q.device)
        for k, jid in enumerate(arm_ids):
            qp = q.clone()
            qp[0, jid] += eps
            pp = tip_fk(env, robot, qp, ids)
            J[:, k] = (pp[0] - p0[0]) / eps
        Jt = J.T
        dq = (Jt @ torch.linalg.solve(J @ Jt + 1e-4 * torch.eye(3, device=q.device), err.unsqueeze(-1))).squeeze(-1)
        dq = dq.clamp(-0.05, 0.05)
        q[0, arm_ids] += dq
        robot.write_joint_position_to_sim_index(position=q, joint_ids=list(ids.values()))
        robot.set_joint_position_target_index(target=q[:, arm_ids], joint_ids=arm_ids)
        step_n(env, robot, 2)
    return q


import json, math
import isaaclab.sim as sim_utils
from isaaclab.sensors import CameraCfg
from isaaclab.utils import configclass
from isaaclab_newton.renderers import NewtonWarpRendererCfg


def _lookat(pos, tgt, up=(0.0, 0.0, 1.0)):
    import numpy as np
    f = np.array(tgt, float) - np.array(pos, float); f /= np.linalg.norm(f)
    y = np.cross(np.array(up, float), f); y /= np.linalg.norm(y)
    z = np.cross(f, y); Rm = np.stack([f, y, z], axis=1)
    tr = Rm[0, 0] + Rm[1, 1] + Rm[2, 2]; sc = math.sqrt(tr + 1.0) * 2
    return ((Rm[2, 1] - Rm[1, 2]) / sc, (Rm[0, 2] - Rm[2, 0]) / sc,
            (Rm[1, 0] - Rm[0, 1]) / sc, 0.25 * sc)


CLOSE_POS = (0.40, -0.22, 0.20)
CLOSE_TGT = (0.15, 0.0, 0.04)


@configclass
class PushSceneCfg(LiftSceneCfg):
    push_cam: CameraCfg = CameraCfg(
        prim_path="{ENV_REGEX_NS}/PushCam",
        offset=CameraCfg.OffsetCfg(pos=CLOSE_POS, rot=_lookat(CLOSE_POS, CLOSE_TGT), convention="world"),
        spawn=sim_utils.PinholeCameraCfg(focal_length=35.0, focus_distance=400.0,
                                        horizontal_aperture=20.955, clipping_range=(0.02, 10.0)),
        width=848, height=480, data_types=["rgb"],
        renderer_cfg=NewtonWarpRendererCfg(), update_period=0.0)


@configclass
class PushEnvCfg(LiftEnvCfg):
    scene: PushSceneCfg = PushSceneCfg(num_envs=1, env_spacing=1.0, replicate_physics=True)


POSES = json.loads((Path(__file__).resolve().parent / "grasp_poses.json").read_text())

with launch_simulation(PushEnvCfg().sim, args_cli):
    cfg = PushEnvCfg()
    cfg.scene.num_envs = 1
    cfg.episode_length_s = 120.0
    if args_cli.usd:
        cfg.scene.robot.spawn.usd_path = args_cli.usd
    cfg.scene.robot.spawn.activate_contact_sensors = True
    cfg.scene.cube.spawn.activate_contact_sensors = True
    cs = args_cli.cube_size
    cfg.scene.cube.spawn.size = (cs, cs, cs)
    cfg.scene.cube.init_state.pos = (0.15, 0.0, cs / 2)
    cfg.scene.robot.spawn.articulation_props = NewtonArticulationCfg(self_collision_enabled=False)
    cfg.events.reset_cube.params["pose_range"] = {
        "x": (args_cli.cube_x - 0.15, args_cli.cube_x - 0.15), "y": (args_cli.cube_y, args_cli.cube_y), "z": (0.0, 0.0)}
    env = ManagerBasedRLEnv(cfg)
    robot = env.scene["robot"]
    try:
        _CAM[0] = env.scene["push_cam"]
    except Exception:
        _CAM[0] = None
    _NEED[0] = True
    ids = {n: i for i, n in enumerate(robot.joint_names)}
    arm_ids = [ids[j] for j in ARM]
    env.reset()
    cp = cube_pos(env)[0]
    print("cube at:", cp.tolist())
    print("cube after reset:", cube_pos(env)[0].tolist())

    def go(q_arm, grip, n=60):
        tgt = robot.data.default_joint_pos.torch.clone()
        tgt[0, arm_ids] = torch.tensor(q_arm, device=env.device)
        for j, sgn in GRIP_SIGNS.items():
            tgt[0, ids[j]] = sgn * grip
        robot.set_joint_position_target_index(target=tgt, joint_ids=list(ids.values()))
        step_n(env, robot, n)

    import importlib.util
    import numpy as np
    spec = importlib.util.spec_from_file_location("s34", str(Path(__file__).resolve().parent / "34_solve_grasp_poses.py"))
    s34 = importlib.util.module_from_spec(spec); spec.loader.exec_module(s34)
    fk = s34.FK()

    DESC_LOG = []
    def go_servo(q_arm, grip, target_world, iters=14, settle=40, tol=0.004):
        q = np.array(q_arm, float)
        tw = np.array(target_world, float)
        go(q.tolist(), grip, settle)
        e = tw - grasp_pos(env)[0].cpu().numpy()
        for it in range(iters):
            if np.linalg.norm(e) < tol:
                break
            p0 = grasp_pos(env)[0].cpu().numpy()
            J = np.zeros((3, 5))
            for k in range(5):
                qp = q.copy(); qp[k] += 0.004
                go(qp.tolist(), grip, settle)
                J[:, k] = (grasp_pos(env)[0].cpu().numpy() - p0) / 0.004
            go(q.tolist(), grip, settle)
            dq = np.linalg.solve(J.T @ J + 1e-2 * np.eye(5), J.T @ e)
            step = 1.0
            for _ in range(6):
                qt = np.clip(q + step * np.clip(dq, -0.15, 0.15), -2.09, 2.09)
                go(qt.tolist(), grip, settle)
                DESC_LOG.append((np.round(grasp_pos(env)[0].cpu().numpy(),4).tolist(), np.round(cube_pos(env)[0].cpu().numpy(),4).tolist()))
                et = tw - grasp_pos(env)[0].cpu().numpy()
                if np.linalg.norm(et) < np.linalg.norm(e):
                    q, e = qt, et
                    break
                step *= 0.5
            else:
                break
        go(q.tolist(), grip, settle)
        return q.tolist()

    go_servo(POSES["above"], args_cli.open, [args_cli.cube_x, args_cli.cube_y, 0.09])
    print("cube after above:", cube_pos(env)[0].tolist())
    print("phase above: tip=", grasp_pos(env)[0].tolist())
    go_servo(POSES["above"], args_cli.open, [args_cli.cube_x, args_cli.cube_y, 0.06], tol=0.002)
    go_servo(POSES["above"], args_cli.open, [args_cli.cube_x, args_cli.cube_y, 0.035], tol=0.002)
    q_down = go_servo(POSES["down"], args_cli.open, [args_cli.cube_x, args_cli.cube_y, cs / 2], tol=0.003)
    print("cube xy now:", cube_pos(env)[0, :2].tolist())
    for i,(t,c) in enumerate(DESC_LOG): print("desc%02d tip=%s cube=%s" % (i,t,c))
    print("phase down: tip=", grasp_pos(env)[0].tolist(), "d_tip=", (cube_pos(env)-grasp_pos(env)).norm().item())
    go(q_down, -0.75, 60)
    print("phase close: r=", robot.data.joint_pos.torch[0, ids["r_joint"]].item(),
          "d_tip=", (cube_pos(env)-grasp_pos(env)).norm().item(), "cube_z=", cube_pos(env)[0, 2].item())
    go_servo(POSES["lift"], -0.75, [args_cli.cube_x, args_cli.cube_y, 0.15])
    step_n(env, robot, 30)
    cz = cube_pos(env)[0, 2].item()
    print("phase lift: cube_z=%.3f tip_z=%.3f" % (cz, grasp_pos(env)[0, 2].item()))
    print("EXPERT_GRASP_OK" if cz > 0.10 else "EXPERT_GRASP_FAIL")
    import json, os as _os
    _os.makedirs(args_cli.outdir, exist_ok=True)
    json.dump(TRACE, open(str(Path(args_cli.outdir) / "trace.json"), "w"), indent=1)
    print("TRACE_N", len(TRACE), "outdir", args_cli.outdir)
    env.close()
