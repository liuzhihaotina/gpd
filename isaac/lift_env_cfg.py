"""ArmPi Ultra Lift 任务配置（阶段 2）：抓 30mm 方块并抬到 >10cm。

夹爪：耦合动作项（1 维 → 6 关节按 mimic 符号同步），open=+0.8 / close=-0.8
（2026-12-12 探针实测：+0.8 指尖距 5.15cm，-0.8 3.17cm，0 位 1cm）。
桌面 = z0 地面；机器人 base init z=0.04；方块 30mm/30g，摩擦 0.9。
"""
import numpy as np
import torch

import isaaclab.sim as sim_utils
from isaaclab.assets import RigidObjectCfg
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.managers import (
    EventTermCfg,
    ObservationGroupCfg,
    ObservationTermCfg,
    RewardTermCfg,
    SceneEntityCfg,
    TerminationTermCfg,
)
from isaaclab.utils import configclass
import isaaclab.envs.mdp as mdp
from isaaclab.envs.mdp.actions.joint_actions import JointPositionAction
from isaaclab.envs.mdp.actions.actions_cfg import JointPositionActionCfg
from isaaclab_newton.physics import NewtonCfg, MJWarpSolverCfg

from reach_env_cfg import ReachSceneCfg, EE_BODY, ARM_JOINTS

GRIP_SIGNS = {"r_joint": 1.0, "l_joint": -1.0, "l_in_joint": -1.0,
              "l_out_joint": 1.0, "r_in_joint": -1.0, "r_out_joint": 1.0}
CUBE_HALF = 0.015
LIFT_GOAL = 0.10


class CoupledGripperAction(JointPositionAction):
    """1 维开合命令 → 6 个夹爪关节按符号同步的位置目标。"""

    cfg: "CoupledGripperActionCfg"

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        names = [self._asset.joint_names[i] for i in self._joint_ids]
        self._signs = torch.tensor([cfg.signs[n] for n in names], device=self.device)

    @property
    def action_dim(self) -> int:
        return 1

    def reset(self, env_ids=None):
        super().reset(env_ids)
        n = self._env.num_envs
        full = (self.cfg.open_pos * self._signs).unsqueeze(0).expand(n, 6).clone()
        if env_ids is not None and not isinstance(env_ids, slice) and len(env_ids) < n:
            cur = self._processed_actions
            if cur.shape[1] == 6:
                full[env_ids] = cur[env_ids] * 0 + full[env_ids]
            self._processed_actions = full
        else:
            self._processed_actions = full

    def process_actions(self, actions: torch.Tensor):
        self._raw_actions = actions
        a = actions[:, :1].clamp(-1.0, 1.0)
        cur = (self._asset.data.joint_pos.torch[:, self._joint_ids[0]] / self._signs[0]).unsqueeze(1)
        r = torch.where(a > 0.5, self.cfg.open_pos,
                        torch.where(a < -0.5, self.cfg.close_pos, cur))  # 中性=保持开度
        self._processed_actions = r * self._signs


@configclass
class CoupledGripperActionCfg(JointPositionActionCfg):
    class_type: type = CoupledGripperAction
    open_pos: float = 1.1   # F1/FK: 指尖距 ~61.6mm
    close_pos: float = 0.32  # Re 更正: gap-r 为 V 形(最小 r≈-0.18)，+0.32→gap28.4mm 轻压夹持；负值区=夹死
    signs: dict = GRIP_SIGNS


def cube_pos(env):
    return env.scene["cube"].data.root_pos_w.torch


_O = None
def _palm_offset():
    """掌系锚定抓取点偏移：闭爪位形下指尖中点相对掌心（FK 一次算定，不随开合动）。"""
    global _O
    if _O is None:
        import importlib.util, json
        from pathlib import Path
        here = Path(__file__).resolve().parent
        spec = importlib.util.spec_from_file_location("s34", here / "34_solve_grasp_poses.py")
        m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
        poses = json.loads((here / "assets/grasp_poses.json").read_text()) if (here / "assets/grasp_poses.json").exists() else json.loads((here / "grasp_poses.json").read_text())
        T = m.FK().transforms(poses["down"], 0.32)
        mid = m.FK().tip(poses["down"], 0.32)
        palm = T["gripper_link"][:3, 3]
        _O = np.linalg.inv(T["gripper_link"][:3, :3]) @ (mid - palm)
    return _O


def grasp_pos(env):
    """抓取坐标系 = 掌系锚定点（闭爪垫中心），不随开合移动 → 奖励/观测信号一致。"""
    import numpy as np
    robot = env.scene["robot"]
    gi = robot.find_bodies("gripper_link")[0][0]
    pw = robot.data.body_pos_w.torch[:, gi]
    qw = robot.data.body_quat_w.torch[:, gi]
    w, x, y, z = qw[:, 0], qw[:, 1], qw[:, 2], qw[:, 3]
    o = torch.tensor(_palm_offset(), device=pw.device, dtype=pw.dtype)
    R = torch.stack([
        torch.stack([1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], -1),
        torch.stack([2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], -1),
        torch.stack([2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)], -1)], 1)
    return pw + torch.einsum("nij,j->ni", R, o)


def ee_cube_dist_tanh(env, std: float):
    robot = env.scene["robot"]
    d = (grasp_pos(env) - cube_pos(env)).norm(dim=-1)
    return 1.0 - torch.tanh(d / std)  # 近=1 远=0（曾误写 tanh(d/std) 导致反向 shaping）


def _held_mask(env):
    robot = env.scene["robot"]
    rj = robot.data.joint_pos.torch[:, robot.joint_names.index("r_joint")]
    d = (cube_pos(env) - grasp_pos(env)).norm(dim=-1)
    return (rj < 0.5) & (d < 0.035)  # open=1.1 / close=0.32，"夹住"= r<0.5


def cube_height_tanh(env, std: float):
    h = cube_pos(env)[:, 2] - CUBE_HALF
    closed = _held_mask(env)
    return torch.tanh(h.clamp(min=0.0) / std) * closed  # 只有夹持时才给抬升分，防拍飞


def grasp_close(env):
    """在方块处闭爪即给分；指尖必须低于方块顶（防"闭爪压顶"局部最优）。"""
    robot = env.scene["robot"]
    rj = robot.data.joint_pos.torch[:, robot.joint_names.index("r_joint")]
    gp = grasp_pos(env)
    d = (cube_pos(env) - gp).norm(dim=-1)
    return ((rj < 0.5) & (d < 0.035) & (gp[:, 2] < 2 * CUBE_HALF - 0.002)).float()


def straddle(env):
    """开爪下降到跨住方块（指尖低于方块顶、水平对准）——桥接 approach→close。"""
    robot = env.scene["robot"]
    rj = robot.data.joint_pos.torch[:, robot.joint_names.index("r_joint")]
    gp = grasp_pos(env)
    cp = cube_pos(env)
    dh = (cp[:, :2] - gp[:, :2]).norm(dim=-1)
    return ((rj > 0.8) & (gp[:, 2] < 2 * CUBE_HALF - 0.005) & (dh < 0.03)).float()


def grasp_milestone(env):
    h = cube_pos(env)[:, 2] - CUBE_HALF
    return ((h > 0.02) & _held_mask(env)).float()


def lift_success(env):
    return ((cube_pos(env)[:, 2] > LIFT_GOAL) & _held_mask(env)).float()


def cube_rel_ee_obs(env):
    robot = env.scene["robot"]
    return cube_pos(env) - grasp_pos(env)


def cube_height_obs(env):
    return (cube_pos(env)[:, 2] - CUBE_HALF).unsqueeze(-1)


@configclass
class LiftSceneCfg(ReachSceneCfg):
    cube: RigidObjectCfg = RigidObjectCfg(
        prim_path="{ENV_REGEX_NS}/Cube",
        spawn=sim_utils.CuboidCfg(
            size=(0.03, 0.03, 0.03),
            rigid_props=sim_utils.RigidBodyPropertiesCfg(),
            mass_props=sim_utils.MassPropertiesCfg(mass=0.03),
            collision_props=sim_utils.CollisionPropertiesCfg(),
            physics_material=sim_utils.RigidBodyMaterialCfg(static_friction=2.5, dynamic_friction=2.5),  # R-h: 实测 k500 下 μ0.9 滑脱、μ2.5 抓住
        ),
        init_state=RigidObjectCfg.InitialStateCfg(pos=(0.15, 0.0, CUBE_HALF)),
    )

    def __post_init__(self):
        self.robot.init_state.pos = (0.0, 0.0, 0.04)
        _home = dict(zip(
            ["joint1", "joint2", "joint3", "joint4", "joint5"], [0.0, -0.3938, 1.3826, 1.6382, 0.0]))
        _home.update({k: 1.1 * v for k, v in GRIP_SIGNS.items()})  # F1: HOME 开爪 ~60mm
        self.robot.init_state.joint_pos = _home


@configclass
class LiftActionsCfg:
    arm = mdp.RelativeJointPositionActionCfg(
        asset_name="robot", joint_names=ARM_JOINTS, scale=0.05, use_zero_offset=True)
    gripper = CoupledGripperActionCfg(
        asset_name="robot", joint_names=list(GRIP_SIGNS.keys()), scale=1.0, use_default_offset=False)


@configclass
class LiftObsPolicyCfg(ObservationGroupCfg):
    joint_pos = ObservationTermCfg(func=mdp.joint_pos_rel)
    joint_vel = ObservationTermCfg(func=mdp.joint_vel_rel)
    actions = ObservationTermCfg(func=mdp.last_action)
    cube_rel_ee = ObservationTermCfg(func=cube_rel_ee_obs)
    cube_height = ObservationTermCfg(func=cube_height_obs)

    def __post_init__(self):
        self.concatenate_terms = True


@configclass
class LiftObservationsCfg:
    policy: LiftObsPolicyCfg = LiftObsPolicyCfg()


@configclass
class LiftRewardsCfg:
    approach = RewardTermCfg(func=ee_cube_dist_tanh, weight=1.0, params={"std": 0.05})
    straddle = RewardTermCfg(func=straddle, weight=1.5)
    close_at_cube = RewardTermCfg(func=grasp_close, weight=1.5)
    grasp = RewardTermCfg(func=grasp_milestone, weight=2.0)
    lift = RewardTermCfg(func=cube_height_tanh, weight=2.0, params={"std": 0.05})
    success = RewardTermCfg(func=lift_success, weight=5.0)
    action_rate = RewardTermCfg(func=mdp.action_rate_l2, weight=-0.005)


@configclass
class LiftTerminationsCfg:
    time_out = TerminationTermCfg(func=mdp.time_out, time_out=True)


def reset_grasp_start(env, env_ids, asset_cfg: SceneEntityCfg, cube_cfg: SceneEntityCfg, frac: float = 0.3):
    """课程：frac 比例的环境从"已夹住+离桌2cm"开始，桥接 close+lift 联合探索链。"""
    import json as _json
    from pathlib import Path as _P
    n = env.num_envs
    base = torch.arange(n, device=env.device) if isinstance(env_ids, slice) else env_ids
    ids = base[torch.rand(len(base), device=env.device) < frac]
    if len(ids) == 0:
        return
    here = _P(__file__).resolve().parent
    poses = _json.loads((here / "assets/grasp_poses.json").read_text()) if (here / "assets/grasp_poses.json").exists() else _json.loads((here / "grasp_poses.json").read_text())
    robot = env.scene[asset_cfg.name]
    q = robot.data.default_joint_pos.torch[ids].clone()
    arm = ["joint1", "joint2", "joint3", "joint4", "joint5"]
    for k, j in enumerate(arm):
        q[:, robot.joint_names.index(j)] = poses["down"][k]
    for j, sg in GRIP_SIGNS.items():
        q[:, robot.joint_names.index(j)] = sg * 0.32  # 课程: 正确闭爪(gap28.4)轻压夹持，非旧3.7mm夹死
    robot.write_joint_state_to_sim_index(position=q, velocity=torch.zeros_like(q), joint_ids=list(range(robot.num_joints)), env_ids=ids)
    gp = grasp_pos(env)[ids]
    cube = env.scene[cube_cfg.name]
    cp = gp + torch.tensor([0.0, 0.0, 0.0], device=env.device)  # 块心=垫中心，已夹持状态开始
    cube.write_root_state_to_sim(torch.cat([cp,
                                            torch.tensor([1.0, 0, 0, 0], device=env.device).expand(len(ids), 4),
                                            torch.zeros(len(ids), 6, device=env.device)], 1), env_ids=ids)


@configclass
class LiftEventsCfg:
    reset_joints = EventTermCfg(
        func=mdp.reset_joints_by_offset, mode="reset",
        params={"asset_cfg": SceneEntityCfg("robot"),
                "position_range": (-0.05, 0.05), "velocity_range": (0.0, 0.0)})
    reset_cube = EventTermCfg(
        func=mdp.reset_root_state_uniform, mode="reset",
        params={"asset_cfg": SceneEntityCfg("cube"),
                "pose_range": {"x": (0.01, 0.05), "y": (-0.06, 0.06), "z": (0.0, 0.0)},  # B2: 绝对 x>=0.16 避底座 footprint
                "velocity_range": {}})
    grasp_start = EventTermCfg(func=reset_grasp_start, mode="reset",
                               params={"asset_cfg": SceneEntityCfg("robot"), "cube_cfg": SceneEntityCfg("cube"), "frac": 0.3})



@configclass
class LiftEnvCfg(ManagerBasedRLEnvCfg):
    scene: LiftSceneCfg = LiftSceneCfg(num_envs=4096, env_spacing=0.6, replicate_physics=True)
    actions: LiftActionsCfg = LiftActionsCfg()
    observations: LiftObservationsCfg = LiftObservationsCfg()
    rewards: LiftRewardsCfg = LiftRewardsCfg()
    terminations: LiftTerminationsCfg = LiftTerminationsCfg()
    events: LiftEventsCfg = LiftEventsCfg()

    def __post_init__(self):
        self.decimation = 4
        self.episode_length_s = 10.0
        self.sim.dt = 1.0 / 120.0
        self.sim.physics = NewtonCfg(solver_cfg=MJWarpSolverCfg(nconmax=64, njmax=600))
