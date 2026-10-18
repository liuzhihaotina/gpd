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


def apply_plane_correction(raw_xy: np.ndarray, path: Path):
    config = json.loads(path.read_text(encoding="utf-8"))
    if config.get("schema") != "perception-plane-correction-v1":
        raise ValueError(f"unsupported correction schema: {config.get('schema')}")
    if not config.get("validation_accepted", False):
        raise ValueError("plane correction validation_accepted is false")
    scale = float(config["scale"])
    rotation = np.asarray(config["rotation"], dtype=float)
    translation = np.asarray(config["translation_m"], dtype=float)
    if rotation.shape != (2, 2) or translation.shape != (2,):
        raise ValueError("invalid plane correction dimensions")
    corrected = scale * rotation @ raw_xy + translation
    return corrected, config


def validate_correction_endpoint(endpoint: np.ndarray, config: dict):
    expected = np.asarray(
        config.get("scope", {}).get("endpoint_pose_xyz_quaternion_wxyz", []),
        dtype=float,
    )
    if expected.shape != (7,):
        raise ValueError("plane correction has no endpoint binding")
    position_error = float(np.linalg.norm(endpoint[:3, 3] - expected[:3]))
    expected_matrix = quaternion_matrix(
        expected[4], expected[5], expected[6], expected[3]
    )
    relative = expected_matrix[:3, :3].T @ endpoint[:3, :3]
    cosine = float(np.clip((np.trace(relative) - 1.0) / 2.0, -1.0, 1.0))
    orientation_error_deg = math.degrees(math.acos(cosine))
    position_limit = float(config.get("scope", {}).get("endpoint_position_tolerance_m", 0.0005))
    orientation_limit = float(config.get("scope", {}).get("endpoint_orientation_tolerance_deg", 0.5))
    if position_error > position_limit or orientation_error_deg > orientation_limit:
        raise ValueError(
            "plane correction endpoint mismatch: "
            f"position={position_error:.6f}m (limit {position_limit:.6f}), "
            f"orientation={orientation_error_deg:.3f}deg (limit {orientation_limit:.3f})"
        )
    return {
        "position_error_m": position_error,
        "orientation_error_deg": orientation_error_deg,
        "position_limit_m": position_limit,
        "orientation_limit_deg": orientation_limit,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--report", required=True, type=Path)
    ap.add_argument("--camera-info", required=True, type=Path,
                    help="YAML containing hand2cam_tf_matrix: camera -> end")
    endpoint_input = ap.add_mutually_exclusive_group(required=True)
    endpoint_input.add_argument("--endpoint-pose", nargs=7, type=float,
                                metavar=("x", "y", "z", "qw", "qx", "qy", "qz"),
                                help="explicit endpoint; historical/offline analysis only")
    endpoint_input.add_argument("--endpoint-from-report", action="store_true",
                                help="use FK captured with required stable home arm state")
    ap.add_argument("--expected-camera-frame", default="depth_camera_link")
    ap.add_argument("--allow-frame-mismatch", action="store_true")
    ap.add_argument("--min-top-points", type=int, default=30)
    ap.add_argument("--min-depth-fraction", type=float, default=0.02)
    ap.add_argument("--max-position-rejection", action="store_true",
                    help="also reject report quality.position_accepted=false")
    ap.add_argument("--output", type=Path)
    ap.add_argument("--plane-correction", type=Path,
                    help="validated perception-plane-correction-v1 JSON")
    args = ap.parse_args()

    # D435i is mounted upstream of ID2. This legacy converter accepts actual
    # endpoint FK and therefore cannot safely infer its camera reference frame.
    import yaml
    camera_config = yaml.safe_load(args.camera_info.read_text(encoding="utf-8"))
    if isinstance(camera_config, dict) and camera_config.get("camera_name") == "d435i":
        raise SystemExit(
            "reject: D435i requires reference-ID2=500 camera FK; use "
            "d435i_reference_camera_chain.py (diagnostic only), not actual endpoint FK"
        )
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
        accepted_samples = [s for s in samples if s.get("frame_accepted") is True]
        # Sampling reports retain rejected frames for diagnosis; base conversion
        # must measure depth quality from the accepted subset only.
        quality_samples = accepted_samples or samples
        top_points = int(np.median([s.get("top_points", 0) for s in quality_samples])) if quality_samples else 0
        depth_fraction = float(np.median([s.get("depth_fraction", 0.0) for s in quality_samples])) if quality_samples else 0.0
    known_height_fallback = (
        report.get("height_validation", {}).get("mode") == "known_object_height_only"
        and report.get("known_height_fallback_enabled") is True
        and report.get("quality", {}).get("accepted") is True
    )
    if top_points < args.min_top_points and not known_height_fallback:
        raise SystemExit("quality reject: too few top points")
    if depth_fraction < args.min_depth_fraction and not known_height_fallback:
        raise SystemExit("quality reject: red depth fraction too low")
    if args.max_position_rejection and not quality.get("accepted", quality.get("position_accepted", False)):
        raise SystemExit("quality reject: report position gate failed")

    hand2cam = load_matrix(args.camera_info, "hand2cam_tf_matrix")
    if args.endpoint_from_report:
        arm_state = report.get("arm_state", {})
        if arm_state.get("required_home") is not True:
            raise SystemExit("report endpoint reject: home arm state was not required")
        if arm_state.get("stable_at_required_home") is not True:
            raise SystemExit("report endpoint reject: arm was not stable at required home")
        endpoint_values = arm_state.get("endpoint_pose_xyz_quaternion_wxyz")
        if not isinstance(endpoint_values, list) or len(endpoint_values) != 7:
            raise SystemExit("report endpoint reject: captured FK missing")
        endpoint_source = "input_report.arm_state captured FK"
    else:
        endpoint_values = args.endpoint_pose
        endpoint_source = "explicit command line; offline/historical analysis only"
    x, y, z, qw, qx, qy, qz = endpoint_values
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

    center_base_raw = center_base[:3].copy()
    center_base_corrected = None
    correction_config = None
    correction_endpoint_check = None
    if args.plane_correction:
        correction_config = json.loads(args.plane_correction.read_text(encoding="utf-8"))
        correction_endpoint_check = validate_correction_endpoint(endpoint, correction_config)
        corrected_xy, correction_config = apply_plane_correction(
            center_base_raw[:2], args.plane_correction
        )
        center_base_corrected = center_base_raw.copy()
        center_base_corrected[:2] = corrected_xy

    result = {
        "schema": "red-object-base-pose-v1",
        "input_report": str(args.report),
        "input_geometry_frame": geometry_frame,
        "expected_camera_frame": args.expected_camera_frame,
        "frame_verified": frame_ok,
        "unverified": unverified,
        "endpoint_pose_xyz_quaternion_wxyz": [
            float(value) for value in endpoint_values
        ],
        "endpoint_source": endpoint_source,
        "endpoint_captured_with_stable_home": bool(args.endpoint_from_report),
        "center_base_m": center_base_raw.tolist(),
        "center_base_raw_m": center_base_raw.tolist(),
        "center_base_corrected_m": (
            center_base_corrected.tolist() if center_base_corrected is not None else None
        ),
        "plane_correction": ({
            "path": str(args.plane_correction),
            "schema": correction_config["schema"],
            "validation_accepted": correction_config["validation_accepted"],
            "validation_max_mm": correction_config["validation_stats"]["max_mm"],
            "overwrites_hand_eye": False,
            "endpoint_check": correction_endpoint_check,
        } if correction_config is not None else None),
        "axis_base": axis_base.tolist(),
        "object_yaw_base_deg": yaw_base,
        "quality": {
            **quality,
            "top_points_median": top_points,
            "red_depth_fraction_median": depth_fraction,
            "height_validation": report.get("height_validation"),
            "known_height_fallback_used": known_height_fallback,
            "temporal": temporal,
        },
        "height_validation": report.get("height_validation"),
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
