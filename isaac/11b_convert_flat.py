#!/usr/bin/env python3
"""阶段 0（云侧）：平铺 USD 转换（run_asset_transformer=False）。

背景：默认分层输出（interface+payloads+Physics variants）在 Isaac Lab 3.0 的
Newton ArticulationView 下报 "No articulations matching pattern"（2026-12-12 实测）。
平铺输出无 variant set，供 Newton 训练使用；分层版保留作 Isaac Sim GUI 编辑用。

用法（云上）：uv run --frozen --extra importers isaaclab -p .../11b_convert_flat.py
"""
from isaaclab.sim.converters import UrdfConverter, UrdfConverterCfg

BASE = "/root/autodl-tmp/isaac_smoke"
cfg = UrdfConverterCfg(
    asset_path=f"{BASE}/assets/armpi_ultra_clean.urdf",
    usd_dir=f"{BASE}/assets/usd_flat",
    force_usd_conversion=True,
    fix_base=True,
    merge_fixed_joints=False,
    joint_drive=UrdfConverterCfg.JointDriveCfg(
        drive_type="force",
        target_type="position",
        gains=UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=100.0, damping=10.0),
    ),
    collision_type="Convex Hull",
    self_collision=False,
    ros_package_paths=[{"name": "armpi_ultra_description", "path": f"{BASE}/assets/armpi_ultra_description"}],
    run_asset_transformer=False,
    run_multi_physics_conversion=False,
)
converter = UrdfConverter(cfg)
print("USD_PATH:", converter.usd_path)
print("CONVERT_FLAT_DONE")
