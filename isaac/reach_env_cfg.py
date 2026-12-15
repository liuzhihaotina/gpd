"""ArmPi Ultra Reach 任务配置（阶段 1，manager-based）。

资产：阶段 0 验证过的平铺 USD（strip-mimic + 补惯量）。
动作：joint1~5 相对关节位置（scale 0.05 rad）；夹爪独立驱动保持默认开度。
观测：joint_pos_rel(11) + joint_vel_rel(11) + last_action(5) + 目标位置(3) + EE相对目标(3) = 33。
奖励：位置误差 tanh  shaping + 动作变化率惩罚。
"""
import torch

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg, AssetBaseCfg
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.managers import (
    EventTermCfg,
    ObservationGroupCfg,
    ObservationTermCfg,
    RewardTermCfg,
    SceneEntityCfg,
    TerminationTermCfg,
)
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.utils import configclass
from isaaclab.utils.math import combine_frame_transforms
import isaaclab.envs.mdp as mdp
from isaaclab_newton.physics import NewtonCfg

USD = "/root/autodl-tmp/isaac_smoke/assets/usd_flat/armpi_ultra_clean/armpi_ultra_clean.usda"
EE_BODY = "gripper_link"  # end_effector_link 无 visual/collision 被 importer 丢弃；掌部作 EE 参考
ARM_JOINTS = ["joint[1-5]"]
GRIP_JOINTS = ["l_joint", "l_in_joint", "l_out_joint", "r_joint", "r_in_joint", "r_out_joint"]


def ee_pos_command_error_obs(env, command_name: str = "ee_pose"):
    """EE-目标误差：命令在 root 系，需经 root 位姿转世界系（与奖励函数同口径）。"""
    robot = env.scene["robot"]
    ee_idx = robot.find_bodies(EE_BODY)[0][0]
    cmd = env.command_manager.get_command(command_name)[:, :3]
    des_w, _ = combine_frame_transforms(robot.data.root_pos_w.torch, robot.data.root_quat_w.torch, cmd)
    return robot.data.body_pos_w.torch[:, ee_idx] - des_w


def command_pos_obs(env, command_name: str = "ee_pose"):
    return env.command_manager.get_command(command_name)[:, :3]


@configclass
class ReachSceneCfg(InteractiveSceneCfg):
    robot: ArticulationCfg = ArticulationCfg(
        prim_path="{ENV_REGEX_NS}/Robot",
        spawn=sim_utils.UsdFileCfg(
            usd_path=USD,
            physics_material=sim_utils.RigidBodyMaterialCfg(
                static_friction=1.5, dynamic_friction=1.5),  # R-h: 指垫摩擦 ≥1.5（默认走 0.5 会滑脱）
        ),
        init_state=ArticulationCfg.InitialStateCfg(pos=(0.0, 0.0, 0.05)),
        actuators={
            "arm": ImplicitActuatorCfg(
                joint_names_expr=ARM_JOINTS, stiffness=100.0, damping=10.0, armature=0.05,
            ),
            # R-h: 夹爪刚度 100→500（damping 同步 50）；1000 过冲更差
            "gripper": ImplicitActuatorCfg(
                joint_names_expr=GRIP_JOINTS, stiffness=500.0, damping=50.0, armature=0.05,
                effort_limit=30.0, effort_limit_sim=30.0,  # 舵机力矩限幅：k500 无限制会NaN（实测），3N·m 稳定
            ),
        },
    )
    ground = AssetBaseCfg(prim_path="/World/ground", spawn=sim_utils.GroundPlaneCfg())
    light = AssetBaseCfg(prim_path="/World/light", spawn=sim_utils.DomeLightCfg(intensity=3000.0))


@configclass
class CommandsCfg:
    ee_pose = mdp.UniformPoseCommandCfg(
        asset_name="robot",
        body_name=EE_BODY,
        resampling_time_range=(3.0, 5.0),
        debug_vis=False,
        ranges=mdp.UniformPoseCommandCfg.Ranges(
            pos_x=(0.08, 0.22), pos_y=(-0.10, 0.10), pos_z=(0.08, 0.25),
            roll=(0.0, 0.0), pitch=(0.0, 0.0), yaw=(0.0, 0.0),
        ),
    )


@configclass
class ActionsCfg:
    arm = mdp.RelativeJointPositionActionCfg(
        asset_name="robot", joint_names=ARM_JOINTS, scale=0.05, use_zero_offset=True,
    )


@configclass
class ObsPolicyCfg(ObservationGroupCfg):
    joint_pos = ObservationTermCfg(func=mdp.joint_pos_rel)
    joint_vel = ObservationTermCfg(func=mdp.joint_vel_rel)
    actions = ObservationTermCfg(func=mdp.last_action)
    target = ObservationTermCfg(func=command_pos_obs)
    ee_err = ObservationTermCfg(func=ee_pos_command_error_obs)

    def __post_init__(self):
        self.concatenate_terms = True
        self.enable_corruption = False


@configclass
class ObservationsCfg:
    policy: ObsPolicyCfg = ObsPolicyCfg()


@configclass
class RewardsCfg:
    track = RewardTermCfg(
        func=mdp.position_command_error_tanh, weight=2.0,
        params={"std": 0.1, "command_name": "ee_pose",
                "asset_cfg": SceneEntityCfg("robot", body_names=[EE_BODY])},
    )
    action_rate = RewardTermCfg(func=mdp.action_rate_l2, weight=-0.01)


@configclass
class TerminationsCfg:
    time_out = TerminationTermCfg(func=mdp.time_out, time_out=True)


@configclass
class EventsCfg:
    reset_joints = EventTermCfg(
        func=mdp.reset_joints_by_offset, mode="reset",
        params={"asset_cfg": SceneEntityCfg("robot"),
                "position_range": (-0.1, 0.1), "velocity_range": (0.0, 0.0)},
    )


@configclass
class ReachEnvCfg(ManagerBasedRLEnvCfg):
    scene: ReachSceneCfg = ReachSceneCfg(num_envs=4096, env_spacing=0.6, replicate_physics=True)
    commands: CommandsCfg = CommandsCfg()
    actions: ActionsCfg = ActionsCfg()
    observations: ObservationsCfg = ObservationsCfg()
    rewards: RewardsCfg = RewardsCfg()
    terminations: TerminationsCfg = TerminationsCfg()
    events: EventsCfg = EventsCfg()

    def __post_init__(self):
        self.decimation = 4
        self.episode_length_s = 8.0
        self.sim.dt = 1.0 / 120.0
        self.sim.physics = NewtonCfg()
