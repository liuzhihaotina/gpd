#!/usr/bin/env python3
"""Lift 验收工具：1-env 加载策略 ckpt，跑 rollout，出
  - trace.json（cube/tipmid/gap/r_joint/reward/最近 body 每步）
  - 近景帧（可抽帧间隔）
  - 自动判定「抓起」：cube_z 相对起始抬升 > 2cm

用法：
  uv run isaaclab -p r43_verify_policy_lift.py --ckpt runs/lift/<ts>/model_2999.pt \
      --usd assets/armpi_ultra_fix3_tex.usdc --frames 240 --frame-every 2 \
      --out /root/autodl-tmp/isaac_smoke/verify_lift
"""
import argparse
import math
import os
import sys

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
parser.add_argument("--ckpt", required=True)
parser.add_argument("--usd", default="/root/autodl-tmp/isaac_smoke/assets/armpi_ultra_fix3_tex.usdc")
parser.add_argument("--frames", type=int, default=240, help="控制步数（30Hz）")
parser.add_argument("--frame-every", type=int, default=2)
parser.add_argument("--num_envs", type=int, default=1)
parser.add_argument("--out", default="/root/autodl-tmp/isaac_smoke/verify_lift")
parser.add_argument("--no-curriculum", action="store_true", help="评估时禁用 grasp_start 课程重置")
parser.add_argument("--std-type", default="auto", choices=["auto", "log", "scalar"])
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
from isaaclab_rl.rsl_rl import (
    RslRlMLPModelCfg, RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg, RslRlVecEnvWrapper,
)
from isaaclab_rl.rsl_rl.utils import (
    check_rsl_rl_version, create_rsl_rl_runner, handle_deprecated_rsl_rl_cfg,
)


def lookat(pos, tgt, up=(0.0, 0.0, 1.0)):
    import numpy as np
    f = np.array(tgt, float) - np.array(pos, float); f /= np.linalg.norm(f)
    y = np.cross(np.array(up, float), f); y /= np.linalg.norm(y)
    z = np.cross(f, y); Rm = np.stack([f, y, z], axis=1)
    tr = Rm[0, 0] + Rm[1, 1] + Rm[2, 2]; s = math.sqrt(tr + 1.0) * 2
    return ((Rm[2, 1] - Rm[1, 2]) / s, (Rm[0, 2] - Rm[2, 0]) / s,
            (Rm[1, 0] - Rm[0, 1]) / s, 0.25 * s)


CP = (0.62, -0.48, 0.34)   # 更宽：能看全夹爪+方块+一段桌面
CT = (0.14, 0.0, 0.05)


@configclass
class VerifyScene(LiftSceneCfg):
    close_cam: CameraCfg = CameraCfg(
        prim_path="{ENV_REGEX_NS}/CloseCam",
        offset=CameraCfg.OffsetCfg(pos=CP, rot=lookat(CP, CT), convention="world"),
        spawn=sim_utils.PinholeCameraCfg(focal_length=24.0, focus_distance=400.0,
                                        horizontal_aperture=20.955, clipping_range=(0.02, 10.0)),
        width=848, height=480, data_types=["rgb"],
        renderer_cfg=NewtonWarpRendererCfg(), update_period=0.0)


@configclass
class VerifyEnvCfg(LiftEnvCfg):
    scene: VerifyScene = VerifyScene(num_envs=1, env_spacing=1.0, replicate_physics=True)


def detect_std_type(ckpt: str) -> str:
    sd = torch.load(ckpt, map_location="cpu", weights_only=False)
    key = "actor_state_dict" if "actor_state_dict" in sd else None
    d = sd.get(key, sd) if key else sd
    for k in d:
        if "log_std_param" in k:
            return "log"
        if "std_param" in k:
            return "scalar"
    return "scalar"


std_type = args_cli.std_type if args_cli.std_type != "auto" else detect_std_type(args_cli.ckpt)
print(f"[verify] ckpt={args_cli.ckpt} std_type={std_type}")

with launch_simulation(VerifyEnvCfg().sim, args_cli):
    cfg = VerifyEnvCfg()
    cfg.scene.num_envs = args_cli.num_envs
    try:  # 训练 env 的方块没配 visual_material → 默认灰，这里补成实机红块
        cfg.scene.cube.spawn.visual_material = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.85, 0.08, 0.08))
    except Exception as _e:
        print("[verify] 方块材质注入失败:", _e)
    cfg.episode_length_s = 60.0
    cfg.scene.robot.spawn.usd_path = args_cli.usd
    if args_cli.no_curriculum and hasattr(cfg.events, "grasp_start"):
        cfg.events.grasp_start = None
        print("[verify] grasp_start 课程已禁用（评估用 canonical home 起始）")
    env = ManagerBasedRLEnv(cfg)
    robot = env.scene["robot"]
    cube = env.scene["cube"]
    cam = env.scene["close_cam"]

    @configclass
    class AgentCfg(RslRlOnPolicyRunnerCfg):
        num_steps_per_env = 24
        experiment_name = "lift_verify"
        actor = RslRlMLPModelCfg(
            hidden_dims=[256, 128, 64], activation="elu",
            distribution_cfg=RslRlMLPModelCfg.GaussianDistributionCfg(
                init_std=0.5, std_type=std_type))
        critic = RslRlMLPModelCfg(hidden_dims=[256, 128, 64], activation="elu")
        algorithm = RslRlPpoAlgorithmCfg(
            num_learning_epochs=5, num_mini_batches=4, learning_rate=1e-3,
            schedule="adaptive", gamma=0.99, lam=0.95, entropy_coef=0.005,
            desired_kl=0.01, max_grad_norm=1.0, value_loss_coef=1.0,
            use_clipped_value_loss=True, clip_param=0.2)

    wrapped = RslRlVecEnvWrapper(env)
    runner = create_rsl_rl_runner(
        wrapped, handle_deprecated_rsl_rl_cfg(AgentCfg(), check_rsl_rl_version()), log_dir=None)
    runner.load(args_cli.ckpt)
    policy = runner.get_inference_policy(device=env.device)
    obs = wrapped.get_observations()

    os.makedirs(args_cli.out, exist_ok=True)
    li = robot.find_bodies("l_out_link")[0][0]
    ri = robot.find_bodies("r_out_link")[0][0]
    rj_i = robot.joint_names.index("r_joint")

    import json
    from PIL import Image
    trace = []
    import yaml
    z0_cfg = 0.015
    try:
        z0_cfg = float(cfg.scene.cube.init_state.pos[2])
    except Exception:
        pass
    z0 = z0_cfg
    for i in range(args_cli.frames):
        obs, rew, dones, info = wrapped.step(policy(obs).detach())
        cp = cube.data.root_pos_w.torch[0]
        lo = robot.data.body_pos_w.torch[0, li]
        ro = robot.data.body_pos_w.torch[0, ri]
        tipmid = (lo + ro) * 0.5
        trace.append({
            "i": i,
            "cube": [round(float(v), 5) for v in cp],
            "tipmid": [round(float(v), 5) for v in tipmid],
            "d_cube_tipmid_mm": round(float((cp - tipmid).norm()) * 1000, 1),
            "gap_mm": round(float((lo - ro).norm()) * 1000, 1),
            "r_joint": round(float(robot.data.joint_pos.torch[0, rj_i]), 4),
            "rew": round(float(rew[0]), 4),
            "lift_mm": round((float(cp[2]) - z0) * 1000, 1),
        })
        if i % args_cli.frame_every == 0:
            cam.update(env.sim.cfg.dt)
            fr = cam.data.output["rgb"][0, ..., :3].cpu().numpy().astype("uint8")
            Image.fromarray(fr).save(os.path.join(args_cli.out, f"f{i:04d}.png"))

    json.dump({"ckpt": args_cli.ckpt, "z0": z0, "trace": trace},
              open(os.path.join(args_cli.out, "trace.json"), "w"), indent=1)
    # 严格判据：抬升 >20mm 且【连续≥10步】(0.33s) 且期间 cube 距指尖中点 <60mm（真夹持）
    max_lift = max(t["lift_mm"] for t in trace)
    max_gap_closed = min(t["gap_mm"] for t in trace)
    max_d = max(t["d_cube_tipmid_mm"] for t in trace)
    run = best = 0
    for t in trace:
        if t["lift_mm"] > 20.0 and t["d_cube_tipmid_mm"] < 60.0:
            run += 1; best = max(best, run)
        else:
            run = 0
    held = [t for t in trace if t["lift_mm"] > 20.0 and t["d_cube_tipmid_mm"] < 60.0]
    print(f"VERIFY frames={args_cli.frames} max_lift_mm={max_lift:.1f} "
          f"held_steps={best} min_gap_mm={max_gap_closed:.1f} max_d_tipmid_mm={max_d:.1f} "
          f"final_lift_mm={trace[-1]['lift_mm']:.1f}")
    ok = best >= 10
    print("VERIFY_GRASP_OK" if ok else "VERIFY_GRASP_FAIL")
    disp = max(((t["cube"][0] - trace[0]["cube"][0]) ** 2 +
                (t["cube"][1] - trace[0]["cube"][1]) ** 2) ** 0.5 for t in trace) * 1000
    print(f"VERIFY cube_xy_displacement_mm={disp:.1f}")
    if disp > 120.0:
        print("VERIFY_WARN_CUBE_EJECTED (方块自身 xy 位移 >120mm → 被打飞，非抓取)")
    env.close()
