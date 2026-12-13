#!/usr/bin/env python3
"""并行规模可视化：N 个环境按网格铺开，高位广角一次性看全。

用法：
  uv run isaaclab -p r44_env_grid.py --num_envs 256 --steps 40 --frames 20 \
      --usd assets/fix3_tex_silver.usdc --out assets/grid256
"""
import argparse
import math
import os
import sys

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
parser.add_argument("--num_envs", type=int, default=256)
parser.add_argument("--steps", type=int, default=40, help="总仿真步数（每 step=decimation 物理步）")
parser.add_argument("--frames", type=int, default=20, help="渲染帧数（均匀抽取）")
parser.add_argument("--usd", default="/root/autodl-tmp/isaac_smoke/assets/fix3_tex_silver.usdc")
parser.add_argument("--ckpt", default="", help="可选策略（空=零动作）")
parser.add_argument("--out", default="/root/autodl-tmp/isaac_smoke/grid")
parser.add_argument("--res", default="1280x720")
parser.add_argument("--no-replicate", action="store_true", help="关闭物理/scheduler 实例复用，每 env 独立 prim（渲染可见）")
parser.add_argument("--std-type", default="scalar", choices=["scalar", "log"])
add_launcher_args(parser)
args_cli = parser.parse_args()

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lift_env_cfg import LiftEnvCfg, LiftSceneCfg

import math as m
import torch
import isaaclab.sim as sim_utils
from isaaclab.envs import ManagerBasedRLEnv
from isaaclab.sensors import CameraCfg
from isaaclab.utils import configclass
from isaaclab_newton.renderers import NewtonWarpRendererCfg

N = args_cli.num_envs
SPACING = 0.6
SIDE = int(math.ceil(math.sqrt(N)))
SPAN = (SIDE - 1) * SPACING + 0.5
W, H = [int(v) for v in args_cli.res.split("x")]


def lookat(pos, tgt, up=(0.0, 0.0, 1.0)):
    import numpy as np
    f = np.array(tgt, float) - np.array(pos, float); f /= np.linalg.norm(f)
    y = np.cross(np.array(up, float), f); y /= np.linalg.norm(y)
    z = np.cross(f, y); Rm = np.stack([f, y, z], axis=1)
    tr = Rm[0, 0] + Rm[1, 1] + Rm[2, 2]; s = math.sqrt(tr + 1.0) * 2
    return ((Rm[2, 1] - Rm[1, 2]) / s, (Rm[0, 2] - Rm[2, 0]) / s,
            (Rm[1, 0] - Rm[0, 1]) / s, 0.25 * s)


# Isaac Lab 的 env 网格以原点为中心（-SPAN/2 .. +SPAN/2）
CX, CY = 0.0, 0.0
D = SPAN * 0.62
CAM_POS = (CX - D * 0.75, CY - D * 0.75, D * 1.05)
CAM_TGT = (CX, CY, 0.0)


@configclass
class GridScene(LiftSceneCfg):
    cam: CameraCfg = CameraCfg(
        prim_path="{ENV_REGEX_NS}/GridCam",
        offset=CameraCfg.OffsetCfg(pos=CAM_POS, rot=lookat(CAM_POS, CAM_TGT), convention="world"),
        spawn=sim_utils.PinholeCameraCfg(focal_length=18.0, focus_distance=4000.0,
                                        horizontal_aperture=20.955, clipping_range=(0.05, 200.0)),
        width=W, height=H, data_types=["rgb"],
        renderer_cfg=NewtonWarpRendererCfg(), update_period=0.0)


@configclass
class GridEnvCfg(LiftEnvCfg):
    scene: GridScene = GridScene(num_envs=N, env_spacing=SPACING, replicate_physics=False)


print(f"[grid] N={N} side={SIDE} span={SPAN:.1f}m cam={tuple(round(v,2) for v in CAM_POS)}")

with launch_simulation(GridEnvCfg().sim, args_cli):
    cfg = GridEnvCfg()
    cfg.scene.num_envs = N
    cfg.scene.replicate_physics = not args_cli.no_replicate
    cfg.episode_length_s = 600.0
    cfg.scene.robot.spawn.usd_path = args_cli.usd
    try:
        cfg.scene.cube.spawn.visual_material = sim_utils.PreviewSurfaceCfg(diffuse_color=(0.85, 0.08, 0.08))
    except Exception:
        pass
    env = ManagerBasedRLEnv(cfg)
    cam = env.scene["cam"]
    o = env.scene.env_origins
    print("[grid] env_origins min", o.min(0).values.tolist(), "max", o.max(0).values.tolist())
    rp = env.scene["robot"].data.root_pos_w.torch
    print("[grid] robot0", rp[0].tolist(), " robotLast", rp[-1].tolist())
    cx = (float(o[:,0].min())+float(o[:,0].max()))/2
    cy = (float(o[:,1].min())+float(o[:,1].max()))/2
    print("[grid] grid center", round(cx,2), round(cy,2))
    os.makedirs(args_cli.out, exist_ok=True)

    policy = None
    if args_cli.ckpt:
        from isaaclab_rl.rsl_rl import (RslRlMLPModelCfg, RslRlOnPolicyRunnerCfg,
                                        RslRlPpoAlgorithmCfg, RslRlVecEnvWrapper)
        from isaaclab_rl.rsl_rl.utils import (check_rsl_rl_version, create_rsl_rl_runner,
                                             handle_deprecated_rsl_rl_cfg)

        @configclass
        class AgentCfg(RslRlOnPolicyRunnerCfg):
            num_steps_per_env = 24
            experiment_name = "grid"
            actor = RslRlMLPModelCfg(hidden_dims=[256, 128, 64], activation="elu",
                                     distribution_cfg=RslRlMLPModelCfg.GaussianDistributionCfg(
                                         init_std=0.5, std_type=args_cli.std_type))
            critic = RslRlMLPModelCfg(hidden_dims=[256, 128, 64], activation="elu")
            algorithm = RslRlPpoAlgorithmCfg(num_learning_epochs=5, num_mini_batches=4,
                                             learning_rate=1e-3, schedule="adaptive", gamma=0.99,
                                             lam=0.95, entropy_coef=0.005, desired_kl=0.01,
                                             max_grad_norm=1.0, value_loss_coef=1.0,
                                             use_clipped_value_loss=True, clip_param=0.2)
        wrapped = RslRlVecEnvWrapper(env)
        runner = create_rsl_rl_runner(wrapped, handle_deprecated_rsl_rl_cfg(
            AgentCfg(), check_rsl_rl_version()), log_dir=None)
        runner.load(args_cli.ckpt)
        policy = runner.get_inference_policy(device=env.device)
        obs = wrapped.get_observations()

    from PIL import Image
    every = max(1, args_cli.steps // max(1, args_cli.frames))
    k = 0
    for i in range(args_cli.steps):
        if policy is not None:
            obs, _, _, _ = wrapped.step(policy(obs).detach())
        else:
            env.step(torch.zeros(N, env.action_manager.total_action_dim, device=env.device))
        if i % every == 0:
            cam.update(env.sim.cfg.dt)
            fr = cam.data.output["rgb"][0, ..., :3].cpu().numpy().astype("uint8")
            Image.fromarray(fr).save(os.path.join(args_cli.out, f"g{k:03d}.png"))
            k += 1
    print(f"GRID_DONE N={N} frames={k} out={args_cli.out}")
    env.close()
