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
add_launcher_args(parser)
args_cli = parser.parse_args()

sys.path.insert(0, "/root/autodl-tmp/isaac_smoke/assets")
from lift_env_cfg import LiftEnvCfg, cube_pos, GRIP_SIGNS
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


def step_n(env, robot, n):
    for _ in range(n):
        robot.write_data_to_sim()
        env.sim.step()
        robot.update(env.sim.cfg.dt)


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


import json
POSES = json.loads((Path(__file__).resolve().parent / "grasp_poses.json").read_text())

with launch_simulation(LiftEnvCfg().sim, args_cli):
    cfg = LiftEnvCfg()
    cfg.scene.num_envs = 1
    if args_cli.usd:
        cfg.scene.robot.spawn.usd_path = args_cli.usd
    cfg.scene.robot.spawn.activate_contact_sensors = True
    for g in ("arm", "gripper"):
        cfg.scene.robot.actuators[g].stiffness = 1000.0
        cfg.scene.robot.actuators[g].damping = 45.0
        cfg.scene.robot.actuators[g].armature = 0.5
    cfg.scene.cube.spawn.activate_contact_sensors = True
    cs = args_cli.cube_size
    cfg.scene.cube.spawn.size = (cs, cs, cs)
    cfg.scene.cube.init_state.pos = (0.15, 0.0, cs / 2)
    cfg.scene.robot.spawn.articulation_props = NewtonArticulationCfg(self_collision_enabled=False)
    cfg.events.reset_cube.params["pose_range"] = {
        "x": (args_cli.cube_x - 0.15, args_cli.cube_x - 0.15), "y": (args_cli.cube_y, args_cli.cube_y), "z": (0.0, 0.0)}
    env = ManagerBasedRLEnv(cfg)
    robot = env.scene["robot"]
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

    # 掌系锚定抓取点：闭爪位形下指尖中点相对掌心的偏移（FK 一次算定，不随开合动）
    _T = fk.transforms(POSES["down"], -0.693)
    _mid = fk.tip(POSES["down"], -0.693)
    _palm = _T["gripper_link"][:3, 3]
    _o = np.linalg.inv(_T["gripper_link"][:3, :3]) @ (_mid - _palm)
    _gi = None
    def gpos(env):
        global _gi
        robot = env.scene["robot"]
        if _gi is None:
            _gi = robot.find_bodies("gripper_link")[0][0]
        pw = robot.data.body_pos_w.torch[0, _gi].cpu().numpy()
        qw = robot.data.body_quat_w.torch[0, _gi].cpu().numpy()
        w, x, y, z = qw
        R = np.array([
            [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
            [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
            [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
        return torch.tensor(pw + R @ _o, device=env.device, dtype=torch.float32)
    grasp_pos = lambda env: gpos(env).unsqueeze(0)

    DESC_LOG = []
    def go_servo(q_arm, grip, target_world, iters=40, settle=40, tol=0.001):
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
            dq = np.linalg.solve(J.T @ J + 1e-3 * np.eye(5), J.T @ e)
            step = 1.0
            for _ in range(6):
                qt = np.clip(q + step * np.clip(dq, -0.25, 0.25), -2.09, 2.09)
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

    go(POSES["above"], args_cli.open, 80)
    print("cube after above:", cube_pos(env)[0].tolist())
    print("phase above: tip=", grasp_pos(env)[0].tolist())
    go(POSES["above"], args_cli.open, 40)
    q_down = POSES["down"]
    go(q_down, args_cli.open, 80)
    print("cube xy now:", cube_pos(env)[0, :2].tolist())
    go(q_down, args_cli.open, 40)
    for i,(t,c) in enumerate(DESC_LOG): print("desc%02d tip=%s cube=%s" % (i,t,c))
    print("phase down: tip=", grasp_pos(env)[0].tolist(), "d_tip=", (cube_pos(env)-grasp_pos(env)).norm().item())
    go(q_down, -0.693, 60)  # F2
    print("phase close: r=", robot.data.joint_pos.torch[0, ids["r_joint"]].item(),
          "d_tip=", (cube_pos(env)-grasp_pos(env)).norm().item(), "cube_z=", cube_pos(env)[0, 2].item())
    go_servo(POSES["lift"], -0.75, [args_cli.cube_x, args_cli.cube_y, 0.15])
    step_n(env, robot, 30)
    cz = cube_pos(env)[0, 2].item()
    print("phase lift: cube_z=%.3f tip_z=%.3f" % (cz, grasp_pos(env)[0, 2].item()))
    print("grasp_z>2cm:", cz > 0.02)
    print("EXPERT_GRASP_OK" if cz > 0.10 else "EXPERT_GRASP_FAIL")
    env.close()
