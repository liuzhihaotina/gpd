"""视觉 env 骨架（蒸馏 / C 评估场共用观测链路）。

三槽对齐部署：wrist RGB 640×400（挂 camera_connet_link，占位外参待手眼覆盖）、
ext RGB+depth 848×480（D435i 取景级复刻）、depth 编码三通道（对齐 depth_encode.encode）。
物理/动作/奖励复用 Lift cfg；渲染走 Warp kitless（newton_renderer）。
相机参数来源：isaac/cameras_replica.json（渲染侧交付 v1）。
"""
import json
from pathlib import Path

import torch

import isaaclab.sim as sim_utils
from isaaclab.sensors import TiledCameraCfg
from isaaclab_newton.renderers import NewtonWarpRendererCfg
from isaaclab.managers import ObservationGroupCfg, ObservationTermCfg, SceneEntityCfg
from isaaclab.utils import configclass
import isaaclab.envs.mdp as mdp

from lift_env_cfg import (
    LiftEnvCfg, LiftSceneCfg, LiftObsPolicyCfg,
)

CAM = json.loads((Path(__file__).resolve().parent / "cameras_replica.json").read_text())
DISPARITY_RANGE = (0.15, 1.5)
HEIGHT_RANGE_MM = (-20.0, 150.0)


def depth_encode_sim(env, sensor_cfg: SceneEntityCfg, randomize: bool = True):
    """sim 深度 → 三通道（视差/离面高度/valid），对齐 ws depth_encode.encode。"""
    import numpy as np
    cam = env.scene[sensor_cfg.name]
    depth = cam.data.output["depth"][..., 0].cpu().numpy()  # (N,H,W)
    pos = cam.data.pos_w.torch.cpu().numpy()
    quat = cam.data.quat_w_world.torch.cpu().numpy()  # wxyz
    n_env, h, w = depth.shape
    ph = CAM["external_d435i"]["usd_pinhole"]
    fx = ph["focal_length_mm"] / ph["horizontal_aperture_mm"] * w
    K = (fx, fx, w / 2, h / 2)
    rng = np.random.default_rng(0)
    out = np.zeros((n_env, h, w, 3), np.uint8)
    for i in range(n_env):
        z = depth[i].astype(float)
        if randomize:
            z = z + rng.normal(0, rng.uniform(0.5, 2.0) / 1000.0, z.shape)
            z[rng.random(z.shape) < rng.uniform(0.0, 0.08)] = 0.0
            fly = rng.random(z.shape) < rng.uniform(0.0, 0.01)
            z[fly] = rng.uniform(0.05, 0.5, int(fly.sum()))
        valid = np.isfinite(z) & (z > 0)
        zz = np.where(valid, z, np.nan)
        lo, hi = DISPARITY_RANGE
        disp = np.clip(1.0 / np.clip(zz, lo, hi), 1 / hi, 1 / lo)
        ch1 = np.where(valid, (disp - 1 / hi) / (1 / lo - 1 / hi), 0.0)
        qw, qx, qy, qz = quat[i]
        R = np.array([
            [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
            [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
            [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]])
        n_c = R.T @ np.array([0.0, 0.0, 1.0])
        d_c = float(pos[i][2])
        u, v = np.meshgrid(np.arange(w), np.arange(h))
        zc = np.nan_to_num(zz, nan=lo)
        P = np.stack([(u - K[2]) * zc / K[0], (v - K[3]) * zc / K[1], zc], -1)
        h_mm = (P @ n_c + d_c) * 1000.0
        lo_h, hi_h = HEIGHT_RANGE_MM
        ch2 = np.where(valid, np.clip((h_mm - lo_h) / (hi_h - lo_h), 0, 1), 0.0)
        ch3 = valid.astype(float)
        out[i] = (np.clip(np.stack([ch1, ch2, ch3], -1), 0, 1) * 255).astype(np.uint8)
    return torch.from_numpy(out).to(env.device).float() / 255.0


def _pinhole(key):
    ph = CAM[key]["usd_pinhole"]
    return sim_utils.PinholeCameraCfg(
        focal_length=ph["focal_length_mm"],
        horizontal_aperture=ph["horizontal_aperture_mm"],
        clipping_range=tuple(ph["clipping_range_m"]),
    )


@configclass
class VisionSceneCfg(LiftSceneCfg):
    wrist_cam: TiledCameraCfg = TiledCameraCfg(
        prim_path="{ENV_REGEX_NS}/Robot/base_link/link1/link2/link3/link4/camera_connet_link/wrist_cam",
        offset=TiledCameraCfg.OffsetCfg(
            pos=tuple(CAM["wrist"]["offset_position_m"]),
            rot=tuple(CAM["wrist"]["offset_quaternion_xyzw"]),
            convention="world"),
        data_types=["rgb"],
        width=CAM["wrist"]["resolution"][0], height=CAM["wrist"]["resolution"][1],
        spawn=_pinhole("wrist"),
        renderer_cfg=NewtonWarpRendererCfg(),
    )
    ext_cam: TiledCameraCfg = TiledCameraCfg(
        prim_path="{ENV_REGEX_NS}/ext_cam",
        offset=TiledCameraCfg.OffsetCfg(
            pos=tuple(CAM["external_d435i"]["position_m"]),
            rot=tuple(CAM["external_d435i"]["quaternion_xyzw"]),
            convention="world"),
        data_types=["rgb", "depth"],
        width=CAM["external_d435i"]["resolution"][0],
        height=CAM["external_d435i"]["resolution"][1],
        spawn=_pinhole("external_d435i"),
        renderer_cfg=NewtonWarpRendererCfg(),
    )


@configclass
class WristObsCfg(ObservationGroupCfg):
    rgb = ObservationTermCfg(func=mdp.image_rgb, params={
        "sensor_cfg": SceneEntityCfg("wrist_cam"), "data_type": "rgb", "channel_first": False, "frame_stack": 1})
    concatenate_terms = False


@configclass
class ExtObsCfg(ObservationGroupCfg):
    rgb = ObservationTermCfg(func=mdp.image_rgb, params={
        "sensor_cfg": SceneEntityCfg("ext_cam"), "data_type": "rgb", "channel_first": False, "frame_stack": 1})
    concatenate_terms = False


@configclass
class DepthObsCfg(ObservationGroupCfg):
    encoded = ObservationTermCfg(func=depth_encode_sim, params={"sensor_cfg": SceneEntityCfg("ext_cam")})
    concatenate_terms = False


@configclass
class VisionObservationsCfg:
    policy: LiftObsPolicyCfg = LiftObsPolicyCfg()
    wrist: WristObsCfg = WristObsCfg()
    ext: ExtObsCfg = ExtObsCfg()
    depth: DepthObsCfg = DepthObsCfg()


@configclass
class VisionEnvCfg(LiftEnvCfg):
    scene: VisionSceneCfg = VisionSceneCfg(num_envs=16, env_spacing=0.6, replicate_physics=True)
    observations: VisionObservationsCfg = VisionObservationsCfg()
