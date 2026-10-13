#!/usr/bin/env python3
"""Convert red-object pose report to ArmPi base frame; read-only.

Input report comes from estimate_red_object_center.py. No servo command.
The report's geometry frame must match the hand2cam matrix camera frame. Use
--allow-frame-mismatch only for diagnosis; it marks output unverified.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np


def load_matrix(path: Path, key: str) -> np.ndarray:
    import yaml
    doc = yaml.safe_load(path.read_text(encoding="utf-8"))
    value = doc[key] if key else doc
    matrix = np.asarray(value, dtype=float)
    if matrix.shape != (4, 4):
        raise ValueError(f"{path}:{key} is not 4x4: {matrix.shape}")
    return matrix


def quaternion_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if norm < 1e-12:
        raise ValueError("zero quaternion")
    x, y, z, w = x/norm, y/norm, z/norm, w/norm
    result = np.eye(4)
    result[:3, :3] = [
        [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)],
    ]
    result[:3, 3] = 0.0
    return result


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--report", required=True, type=Path)
    ap.add_argument("--camera-info", required=True, type=Path,
                    help="YAML containing hand2cam_tf_matrix: camera -> end")
    ap.add_argument("--endpoint-pose", required=True, nargs=7, type=float,
                    metavar=("x", "y", "z", "qw", "qx", "qy", "qz"))
    ap.add_argument("--expected-camera-frame", default="depth_camera_link")
    ap.add_argument("--allow-frame-mismatch", action="store_true")
    ap.add_argument("--min-top-points", type=int, default=30)
    ap.add_argument("--min-depth-fraction", type=float, default=0.02)
    ap.add_argument("--max-position-rejection", action="store_true",
                    help="also reject report quality.position_accepted=false")
    ap.add_argument("--output", type=Path)
    args = ap.parse_args()

    report = json.loads(args.report.read_text(encoding="utf-8"))
    geometry_frame = report.get("frames", {}).get("output_center", "unknown")
    frame_ok = geometry_frame == args.expected_camera_frame
    unverified = not frame_ok
    if not frame_ok and not args.allow_frame_mismatch:
        raise SystemExit(
            f"frame mismatch: report={geometry_frame!r}, "
            f"expected={args.expected_camera_frame!r}; "
            "refuse base conversion"
        )
    quality = report.get("quality", {})
    depth = report.get("depth", {})
    temporal = report.get("temporal_quality", {})
    pose = report.get("pose", {})
    if "top_points" in depth:
        top_points = int(depth.get("top_points", 0))
        depth_fraction = float(depth.get("red_depth_fraction", 0.0))
    else:
        samples = report.get("samples", [])
        top_points = int(np.median([s.get("top_points", 0) for s in samples])) if samples else 0
        depth_fraction = float(np.median([s.get("depth_fraction", 0.0) for s in samples])) if samples else 0.0
    if top_points < args.min_top_points:
        raise SystemExit("quality reject: too few top points")
    if depth_fraction < args.min_depth_fraction:
        raise SystemExit("quality reject: red depth fraction too low")
    if args.max_position_rejection and not quality.get("accepted", quality.get("position_accepted", False)):
        raise SystemExit("quality reject: report position gate failed")

    hand2cam = load_matrix(args.camera_info, "hand2cam_tf_matrix")
    x, y, z, qw, qx, qy, qz = args.endpoint_pose
    endpoint = quaternion_matrix(qx, qy, qz, qw)
    endpoint[:3, 3] = [x, y, z]
    center_camera = np.asarray(pose["center_m"], dtype=float)
    if "axis_camera" in pose:
        axis_camera = np.asarray(pose["axis_camera"], dtype=float)
    else:
        yaw = math.radians(float(pose["axis_camera_deg_xy_mod_180"]))
        axis_camera = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    center_h = np.r_[center_camera, 1.0]
    axis_h = np.r_[axis_camera, 0.0]
    center_base = endpoint @ hand2cam @ center_h
    axis_base = endpoint[:3, :3] @ hand2cam[:3, :3] @ axis_camera
    axis_base /= max(np.linalg.norm(axis_base), 1e-12)
    yaw_base = math.degrees(math.atan2(axis_base[1], axis_base[0]))

    result = {
        "schema": "red-object-base-pose-v1",
        "input_report": str(args.report),
        "input_geometry_frame": geometry_frame,
        "expected_camera_frame": args.expected_camera_frame,
        "frame_verified": frame_ok,
        "unverified": unverified,
        "center_base_m": center_base[:3].tolist(),
        "axis_base": axis_base.tolist(),
        "object_yaw_base_deg": yaw_base,
        "quality": {
            **quality,
            "top_points_median": top_points,
            "red_depth_fraction_median": depth_fraction,
            "temporal": temporal,
        },
        "source": report.get("source", "rgb_silhouette+registered_sparse_top_depth"),
        "servo_command_sent": False,
    }
    text = json.dumps(result, ensure_ascii=False, indent=2) + "\n"
    print(text, end="")
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text, encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
