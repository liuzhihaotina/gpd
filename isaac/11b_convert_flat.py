#!/usr/bin/env python3
"""阶段 0（云侧）：平铺 USD 转换（run_asset_transformer=False）。

背景：默认分层输出（interface+payloads+Physics variants）在 Isaac Lab 3.0 的
Newton ArticulationView 下报 "No articulations matching pattern"（2026-12-12 实测）。
平铺输出无 variant set，供 Newton 训练使用；分层版保留作 Isaac Sim GUI 编辑用。

用法（云上）：uv run --frozen --extra importers isaaclab -p .../11b_convert_flat.py
"""
import argparse
from isaaclab.sim.converters import UrdfConverter, UrdfConverterCfg
_ap = argparse.ArgumentParser()
_ap.add_argument("--collision_type", default="Convex Decomposition")
_ap.add_argument("--urdf", default=f"/root/autodl-tmp/isaac_smoke/assets/armpi_ultra_clean.urdf")
_ap.add_argument("--usd_dir", default=None)
_args, _ = _ap.parse_known_args()

BASE = "/root/autodl-tmp/isaac_smoke"
cfg = UrdfConverterCfg(
    asset_path=_args.urdf,
    usd_dir=_args.usd_dir or (f"{BASE}/assets/usd_flat" if _args.collision_type == "Convex Hull" else f"{BASE}/assets/usd_decomp"),
    force_usd_conversion=True,
    fix_base=True,
    merge_fixed_joints=False,
    joint_drive=UrdfConverterCfg.JointDriveCfg(
        drive_type="force",
        target_type="position",
        gains=UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=100.0, damping=10.0),
    ),
    collision_type=_args.collision_type,
    self_collision=False,
    ros_package_paths=[{"name": "armpi_ultra_description", "path": f"{BASE}/assets/armpi_ultra_description"}],
    run_asset_transformer=False,
    run_multi_physics_conversion=False,
)
converter = UrdfConverter(cfg)
print("USD_PATH:", converter.usd_path)
print("CONVERT_FLAT_DONE")
