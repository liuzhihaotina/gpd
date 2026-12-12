#!/usr/bin/env python3
"""阶段 0（云侧）：转换后 USD 空场景站立验证（manager-based 最小环境，kitless 已验证路径）。

用法（云上 IsaacLab 目录）：
  uv run --frozen isaaclab -p .../12_verify_asset.py \
      --usd .../usd_flat/armpi_ultra_clean/armpi_ultra_clean.usda

判据：零动作 200 步后 root 漂移 < 5mm、关节偏离初始 < 0.05 rad、无 NaN。
"""
import argparse
import torch

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
parser.add_argument("--usd", default="/root/autodl-tmp/isaac_smoke/assets/usd_flat/armpi_ultra_clean/armpi_ultra_clean.usda")
parser.add_argument("--steps", type=int, default=200)
parser.add_argument("--drive-all", action="store_true", help="mimic 关节也给 PD（隔离 mimic 约束问题）")
parser.add_argument("--no-ground", action="store_true", help="去掉地面（隔离接触问题）")
parser.add_argument("--stiffness", type=float, default=100.0)
parser.add_argument("--damping", type=float, default=10.0)
add_launcher_args(parser)
args_cli = parser.parse_args()

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg, AssetBaseCfg
from isaaclab.envs import ManagerBasedRLEnv, ManagerBasedRLEnvCfg
from isaaclab.managers import ObservationGroupCfg, ObservationTermCfg, SceneEntityCfg, TerminationTermCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.utils import configclass
from isaaclab.envs import mdp
from isaaclab_newton.physics import NewtonCfg
import isaaclab.envs.mdp as mdp_terms


@configclass
class VerifySceneCfg(InteractiveSceneCfg):
    robot: ArticulationCfg = ArticulationCfg(
        prim_path="{ENV_REGEX_NS}/Robot",
        spawn=sim_utils.UsdFileCfg(usd_path=args_cli.usd),
        init_state=ArticulationCfg.InitialStateCfg(pos=(0.0, 0.0, 0.05)),
        actuators={
            "arm": ImplicitActuatorCfg(
                joint_names_expr=[".*"] if args_cli.drive_all else ["joint[1-5]", "r_joint"],
                stiffness=args_cli.stiffness, damping=args_cli.damping,
                armature=0.05,  # 舵机转子惯量：URDF 未写，不加则显式 PD 在微小指节惯量下爆炸
            ),
        },
    )
    ground = AssetBaseCfg(
        prim_path="/World/ground",
        spawn=sim_utils.GroundPlaneCfg(),
        init_state=AssetBaseCfg.InitialStateCfg(pos=(0.0, 0.0, -10.0 if args_cli.no_ground else 0.0)),
    )
    light = AssetBaseCfg(prim_path="/World/light", spawn=sim_utils.DomeLightCfg(intensity=3000.0))


@configclass
class ObsCfg(ObservationGroupCfg):
    joint_pos = ObservationTermCfg(func=mdp_terms.joint_pos)

    def __post_init__(self):
        self.concatenate_terms = True


@configclass
class ObservationsCfg:
    policy: ObsCfg = ObsCfg()


@configclass
class ActionsCfg:
    arm = mdp.JointPositionActionCfg(
        asset_name="robot", joint_names=[".*"] if args_cli.drive_all else ["joint[1-5]", "r_joint"],
        scale=0.0, use_default_offset=True,
    )


@configclass
class TerminationsCfg:
    time_out = TerminationTermCfg(func=mdp_terms.time_out)


@configclass
class VerifyEnvCfg(ManagerBasedRLEnvCfg):
    scene: VerifySceneCfg = VerifySceneCfg(num_envs=1, env_spacing=1.0)
    observations: ObservationsCfg = ObservationsCfg()
    actions: ActionsCfg = ActionsCfg()
    rewards: object = None
    terminations: TerminationsCfg = TerminationsCfg()

    def __post_init__(self):
        self.decimation = 4
        self.episode_length_s = 10.0
        self.sim.dt = 1.0 / 120.0
        self.sim.physics = NewtonCfg()


with launch_simulation(VerifyEnvCfg().sim, args_cli):
    cfg = VerifyEnvCfg()
    env = ManagerBasedRLEnv(cfg)
    robot = env.scene["robot"]
    init_pos = robot.data.joint_pos.torch.clone()
    init_root = robot.data.root_pos_w.torch.clone()
    zero = torch.zeros(env.num_envs, env.action_manager.total_action_dim, device=env.device)
    for i in range(args_cli.steps):
        env.step(zero)
        jp = robot.data.joint_pos.torch
        if torch.isnan(jp).any():
            bad = torch.isnan(jp[0]).nonzero().flatten().tolist()
            print(f"NaN at step {i}, joints idx {bad}")
            print("names:", robot.joint_names)
            print("joint_pos:", jp[0].tolist())
            print("joint_vel:", robot.data.joint_vel.torch[0].tolist())
            break
    jp = robot.data.joint_pos.torch
    rp = robot.data.root_pos_w.torch
    drift = (jp - init_pos).abs().max().item()
    root_drift = (rp - init_root).abs().max().item()
    nan = bool(torch.isnan(jp).any() or torch.isnan(rp).any())
    print(f"steps={args_cli.steps} joints={jp.shape[1]}")
    print(f"max_joint_drift_rad={drift:.5f} max_root_drift_m={root_drift:.5f} nan={nan}")
    print("VERIFY_PASS" if (not nan and drift < 0.05 and root_drift < 0.005) else "VERIFY_FAIL")
    env.close()
