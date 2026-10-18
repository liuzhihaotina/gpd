#!/usr/bin/env python3
"""Plan a staged ArmPi grasp from a manually measured table-grid center.

Read-only planner for the current 28 mm red block and its calibrated reference
orientation. It computes wrist ID2, an empirical ID2-dependent TCP correction,
pitch candidates, high/near/grasp poses, and optionally checks strict IK on the
robot. It never publishes /servo_controller.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import shlex
import subprocess
import sys
from pathlib import Path

import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

# Grid fixed point in base XY, fitted from poses 1,2,3,4,6.
FIXED_POINT_BASE_XY_M = np.array([0.04542548833, 0.03617133410])
# SDK FK endpoint -> physical gripper center, endpoint coordinates. XY fit only;
# Tz is observable because endpoint orientation changed among calibration poses.
END_TCP_M = np.array([-0.04073632180, 0.00908331415, -0.03106667297])

# Same block orientation anchors from successful positions A and B.
YAW_A_DEG = -12.23992379
ID2_A = 500.0
YAW_B_DEG = 22.80001039
ID2_B = 655.0

# Difference between nominal TCP-model FK XY and final successful FK XY.
CORRECTION_A_M = np.array([-0.00103700, -0.00155400])
CORRECTION_B_M = np.array([-0.00007351, -0.00583578])

# Empirical grasp FK-z anchors for this 28 mm block. E succeeded at pitch 45
# with a higher FK origin because FK origin is not the fingertip center.
PITCH_Z_ANCHORS = ((45.0, 0.026820), (55.2, 0.011592))
DEFAULT_PITCHES = (55.2, 50.0, 45.0, 40.0, 35.0, 66.0)
# One physical grasp at trial 13. This is not a global pitch/height calibration.
NEAR_BASE_CENTER_M = np.array([0.12395905098139764, -0.002954741115236706])
NEAR_BASE_RADIUS_M = 0.005  # diagnostic neighborhood, not validated grasp area
NEAR_BASE_VERIFIED_RADIUS_M = 0.001
NEAR_BASE_PITCH_DEG = 66.0
NEAR_BASE_HEIGHT_MM = 28.0
NEAR_BASE_ZS = {"high": 0.080, "near": 0.040, "grasp": 0.020, "lift": 0.040}
HOME_PULSES = [500, 600, 825, 110, 500]
GRIPPER_OPENING_WIDTH_M = 0.062
ID2_ZERO_PULSE = 500.0
ID2_PULSES_PER_DEG = 5.4
CORE_ID2_RANGE = (500, 655)
OBSERVED_SUCCESS_ID2_RANGE = (452, 698)
MAX_AUTO_FINGER_HEIGHT_DIFFERENCE_MM = 12.0
# Successful pitch=55.2 grasp-height anchors. C-R20 used the standard target;
# D succeeded with a raised close target to tolerate wrist-induced tip split.
ADAPTIVE_HEIGHT_C_ID2 = 564.3679149601926
ADAPTIVE_HEIGHT_C_Z_M = 0.011592
ADAPTIVE_HEIGHT_D_ID2 = 697.9226298851092
ADAPTIVE_HEIGHT_D_Z_M = 0.025134


def rotation_matrix(pitch_deg: float, yaw_deg: float) -> np.ndarray:
    pitch = math.radians(pitch_deg)
    yaw = math.radians(yaw_deg)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    # Rz(yaw) @ Ry(pitch), matching observed SDK FK roll~=0 convention.
    return np.array([
        [cy * cp, -sy, cy * sp],
        [sy * cp, cy, sy * sp],
        [-sp, 0.0, cp],
    ])


def solve_nominal_fk_xy(center_base_xy: np.ndarray, pitch_deg: float) -> tuple[np.ndarray, float]:
    endpoint_xy = center_base_xy.copy()
    for _ in range(100):
        yaw_deg = math.degrees(math.atan2(endpoint_xy[1], endpoint_xy[0]))
        next_xy = center_base_xy - (rotation_matrix(pitch_deg, yaw_deg) @ END_TCP_M)[:2]
        if np.linalg.norm(next_xy - endpoint_xy) < 1e-12:
            endpoint_xy = next_xy
            break
        endpoint_xy = next_xy
    yaw_deg = math.degrees(math.atan2(endpoint_xy[1], endpoint_xy[0]))
    return endpoint_xy, yaw_deg


def id2_from_yaw(yaw_deg: float, object_direction_offset_deg: float) -> float:
    # Sign for arbitrary object rotation has not yet been physically validated.
    # Offset=0 is the fully tested reference orientation used by A-E.
    effective_yaw = yaw_deg - object_direction_offset_deg
    slope = (ID2_B - ID2_A) / (YAW_B_DEG - YAW_A_DEG)
    return ID2_A + slope * (effective_yaw - YAW_A_DEG)


def tcp_correction(id2: float) -> tuple[np.ndarray, float]:
    fraction = (id2 - ID2_A) / (ID2_B - ID2_A)
    correction = CORRECTION_A_M + fraction * (CORRECTION_B_M - CORRECTION_A_M)
    return correction, fraction


def predicted_finger_height_difference_mm(id2: float, pitch_deg: float) -> float:
    """Estimate tip-height split caused by wrist roll around an inclined tool axis.

    Geometry is approximate but matches the D-point observation closely. It is
    used as a safety gate, not as a precision correction.
    """
    wrist_deg = (id2 - ID2_ZERO_PULSE) / ID2_PULSES_PER_DEG
    return (
        GRIPPER_OPENING_WIDTH_M
        * abs(math.sin(math.radians(wrist_deg)))
        * abs(math.cos(math.radians(pitch_deg)))
        * 1000.0
    )


def grasp_z_for_pitch(pitch_deg: float, object_height_mm: float) -> float:
    (p0, z0), (p1, z1) = PITCH_Z_ANCHORS
    slope = (z1 - z0) / (p1 - p0)
    # Object-height adjustment is provisional: raise fingertip target by half
    # the height difference relative to the calibrated 28 mm block.
    return z0 + slope * (pitch_deg - p0) + (object_height_mm - 28.0) / 2000.0


def stage_zs(pitch_deg: float, object_height_mm: float, id2: float) -> tuple[dict[str, float], dict]:
    grasp = grasp_z_for_pitch(pitch_deg, object_height_mm)
    strategy = {
        "name": "standard_height",
        "evidence": "height model interpolates successful C-R20/E pitch anchors",
        "physically_validated_at_requested_configuration": (
            (abs(pitch_deg - 55.2) <= 0.2 and abs(id2 - ADAPTIVE_HEIGHT_C_ID2) <= 2.0)
            or (abs(pitch_deg - 45.0) <= 0.2 and abs(id2 - 452.2725035290583) <= 2.0)
        ),
        "height_offset_m": 0.0,
    }
    # At pitch 55.2, interpolate only inside two successful physical anchors.
    # This replaces a blanket tip-height rejection with a strategy backed by
    # C-R20 and D. Interior values remain interpolation, not direct validation.
    if (abs(pitch_deg - 55.2) <= 0.2
            and ADAPTIVE_HEIGHT_C_ID2 < id2 <= ADAPTIVE_HEIGHT_D_ID2):
        fraction = ((id2 - ADAPTIVE_HEIGHT_C_ID2)
                    / (ADAPTIVE_HEIGHT_D_ID2 - ADAPTIVE_HEIGHT_C_ID2))
        adaptive_z = (ADAPTIVE_HEIGHT_C_Z_M
                      + fraction * (ADAPTIVE_HEIGHT_D_Z_M - ADAPTIVE_HEIGHT_C_Z_M))
        offset = max(0.0, adaptive_z - grasp)
        grasp += offset
        strategy = {
            "name": "c_d_interpolated_raised_close",
            "evidence": "interpolation between successful C-R20 and D close-height anchors",
            "physically_validated_at_requested_configuration": (
                abs(id2 - ADAPTIVE_HEIGHT_D_ID2) <= 1.0
                and abs(pitch_deg - 55.2) <= 0.2
            ),
            "anchor_id2": [ADAPTIVE_HEIGHT_C_ID2, ADAPTIVE_HEIGHT_D_ID2],
            "anchor_grasp_z_m": [ADAPTIVE_HEIGHT_C_Z_M, ADAPTIVE_HEIGHT_D_Z_M],
            "fraction": fraction,
            "height_offset_m": offset,
        }
    # Keep near above the raised close target and transfer at least 20 mm above.
    near = max(0.031592, grasp + 0.005)
    high = max(0.062779, near + 0.020)
    return ({"high": high, "near": near, "grasp": grasp, "lift": grasp + 0.020},
            strategy)


def remote_ik(position: list[float], pitch: float) -> dict:
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET

    request = (
        "{position: [%0.8f, %0.8f, %0.8f], pitch: %0.8f, "
        "pitch_range: [%0.8f, %0.8f], resolution: 0.1, duration: 7.0}"
        % (*position, pitch, pitch, pitch)
    )
    remote = f"""export ROS_DOMAIN_ID=100
source /opt/ros/humble/setup.zsh
source /home/ubuntu/ros2_ws/install/setup.zsh
timeout 20 ros2 service call /kinematics/set_pose_target kinematics_msgs/srv/SetRobotPose '{request}'
"""
    environment = os.environ.copy()
    environment["SSHPASS"] = ARM_SSH_PASSWORD
    command = [
        "sshpass", "-e", "ssh", "-T", "-o", "StrictHostKeyChecking=no",
        "-o", "ConnectTimeout=10", ROBOT_SSH_TARGET,
        "docker exec -i -u ubuntu ArmPiUltra /bin/zsh -lc " + shlex.quote(remote),
    ]
    try:
        result = subprocess.run(command, env=environment, capture_output=True,
                                text=True, timeout=30, check=False)
        output = result.stdout + "\n" + result.stderr
    except subprocess.TimeoutExpired as exc:
        output = (str(exc.stdout or "") + "\n" + str(exc.stderr or "")
                  + "\nstrict IK service timeout after 30s")
        return {
            "strict_ok": False,
            "raw_pulse_id6_to_id2": [],
            "rpy_deg": [],
            "returncode": 124,
            "error_tail": output[-1000:],
        }
    pulse_match = re.search(r"pulse=\[([^\]]*)\]", output)
    rpy_match = re.search(r"rpy=\[([^\]]*)\]", output)
    pulse = ([int(float(value.strip())) for value in pulse_match.group(1).split(",") if value.strip()]
             if pulse_match else [])
    rpy = ([float(value.strip()) for value in rpy_match.group(1).split(",") if value.strip()]
           if rpy_match else [])
    strict_ok = (
        result.returncode == 0 and len(pulse) == 5 and len(rpy) >= 2
        and abs(rpy[1] - pitch) <= 0.2
    )
    return {
        "strict_ok": strict_ok,
        "raw_pulse_id6_to_id2": pulse,
        "rpy_deg": rpy,
        "returncode": result.returncode,
        "error_tail": "" if strict_ok else output[-1000:],
    }


def pulse_margin(pulses: list[int]) -> int:
    return min(min(value, 1000 - value) for value in pulses)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    input_mode = parser.add_mutually_exclusive_group(required=True)
    input_mode.add_argument("--forward-mm", type=float,
                            help="fixed point to block center: forward is positive")
    input_mode.add_argument("--base-x-m", type=float,
                            help="object center x directly in robot base frame")
    lateral = parser.add_mutually_exclusive_group()
    lateral.add_argument("--left-mm", type=float, help="left is positive base y")
    lateral.add_argument("--right-mm", type=float, help="right distance; converted to negative base y")
    parser.add_argument("--base-y-m", type=float,
                        help="object center y directly in robot base frame; requires --base-x-m")
    parser.add_argument("--object-height-mm", type=float, default=28.0)
    parser.add_argument("--object-direction-offset-deg", type=float, default=0.0,
                        help="legacy experimental angle; never use as cube edge direction")
    parser.add_argument("--cube-edge-base-deg", type=float,
                        help="explicit selected cube XY edge angle in robot base frame")
    parser.add_argument("--gripper-parallel-edge", action="store_true",
                        help="physical validation: gripper direction parallel selected edge")
    parser.add_argument("--validated-id2-pulse", type=int,
                        help="ID2 pulse physically validated for selected edge relation")
    parser.add_argument("--cube-edge-selection", type=Path,
                        help="read-only two-edge minimum-rotation proposal; never authorizes motion")
    parser.add_argument("--allow-experimental-pitch66", action="store_true",
                        help="include pitch66 outside trial13 local scope; supervised only")
    parser.add_argument("--allow-experimental-unknown-height", action="store_true",
                        help="allow measured non-28mm height in experimental pitch66 diagnostics")
    parser.add_argument("--pitches", type=float, nargs="+", default=list(DEFAULT_PITCHES))
    parser.add_argument("--no-ik", action="store_true", help="skip remote strict IK calls")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()

    selection_report = None
    if args.cube_edge_selection:
        if (args.cube_edge_base_deg is not None or args.validated_id2_pulse is not None
                or args.gripper_parallel_edge):
            parser.error("edge selection cannot be combined with manual edge/ID2 flags")
        from select_cube_edge_min_rotation import validate_proposal
        try:
            selection_report = json.loads(args.cube_edge_selection.read_text(encoding="utf-8"))
            validate_proposal(selection_report)
        except (ValueError, KeyError, TypeError) as exc:
            parser.error(f"invalid cube edge proposal: {exc}")
        selected = selection_report["selected"]
        args.cube_edge_base_deg = selected["edge_deg"]
        args.validated_id2_pulse = selected["id2"]
        args.gripper_parallel_edge = True  # Requested FK relation, NOT physical validation.
    if not math.isfinite(args.object_direction_offset_deg) or args.object_direction_offset_deg != 0:
        parser.error("legacy direction offset cannot drive ID2; provide explicit cube edge calibration")
    if args.cube_edge_base_deg is not None and not math.isfinite(args.cube_edge_base_deg):
        parser.error("cube edge angle must be finite")
    if not 1.0 <= args.object_height_mm <= 100.0:
        parser.error("--object-height-mm must be in 1..100")
    cube_direction_args = (
        args.cube_edge_base_deg is not None,
        args.gripper_parallel_edge,
        args.validated_id2_pulse is not None,
    )
    if any(cube_direction_args) and not all(cube_direction_args):
        parser.error("cube direction requires edge angle, --gripper-parallel-edge, and validated ID2 pulse")
    if args.cube_edge_base_deg is None and args.object_direction_offset_deg != 0:
        parser.error("legacy direction offset cannot drive ID2; provide explicit cube edge calibration")
    if args.validated_id2_pulse is not None and not 0 <= args.validated_id2_pulse <= 1000:
        parser.error("--validated-id2-pulse must be in 0..1000")
    if args.base_x_m is not None:
        if args.base_y_m is None:
            parser.error("--base-x-m requires --base-y-m")
        if args.left_mm is not None or args.right_mm is not None:
            parser.error("base input cannot be combined with --left-mm/--right-mm")
        left_mm = None
        grid_xy_m = None
        center_base_xy = np.array([args.base_x_m, args.base_y_m], dtype=float)
        input_description = {
            "mode": "base_xy",
            "center_base_m": center_base_xy.tolist(),
        }
    else:
        if args.base_y_m is not None:
            parser.error("--base-y-m requires --base-x-m")
        if args.left_mm is None and args.right_mm is None:
            parser.error("grid input requires --left-mm or --right-mm")
        left_mm = args.left_mm if args.left_mm is not None else -args.right_mm
        grid_xy_m = np.array([args.forward_mm, left_mm]) / 1000.0
        center_base_xy = FIXED_POINT_BASE_XY_M + grid_xy_m
        input_description = {
            "mode": "grid",
            "grid_center_mm": [args.forward_mm, left_mm],
            "center_base_m": center_base_xy.tolist(),
        }

    candidates = []
    near_base_distance_m = float(np.linalg.norm(center_base_xy - NEAR_BASE_CENTER_M))
    near_base_scope = (
        near_base_distance_m <= NEAR_BASE_RADIUS_M
        and abs(args.object_height_mm - NEAR_BASE_HEIGHT_MM) < 1e-6
        and args.object_direction_offset_deg == 0
    )
    experimental_pitch66_scope = (
        args.allow_experimental_pitch66
        and (abs(args.object_height_mm - NEAR_BASE_HEIGHT_MM) < 1e-6
             or args.allow_experimental_unknown_height)
    )
    for pitch in args.pitches:
        is_pitch66 = abs(pitch - NEAR_BASE_PITCH_DEG) < 1e-6
        experimental_pitch66 = is_pitch66 and experimental_pitch66_scope
        if is_pitch66 and not near_base_scope and not experimental_pitch66:
            continue
        near_base = is_pitch66 and near_base_scope
        nominal_xy, radial_yaw = solve_nominal_fk_xy(center_base_xy, pitch)
        if args.cube_edge_base_deg is not None:
            # Explicit, physically validated cube edge mapping. Do not mix object
            # edge angle with the arm's radial yaw; pulse stays fixed at anchor.
            id2_float = float(args.validated_id2_pulse)
        else:
            id2_float = id2_from_yaw(radial_yaw, 0.0)
        id2 = int(round(id2_float))
        correction, fraction = tcp_correction(id2_float)
        command_xy = nominal_xy + correction
        if near_base:
            zs = NEAR_BASE_ZS.copy()
            grasp_height_strategy = {
                "name": "trial13_near_base_pitch66",
                "evidence": "one successful 28mm red-block lift and replacement at trial 13",
                "physically_validated_at_requested_configuration": False,
                "reference_position_match": (
                    near_base_distance_m <= NEAR_BASE_VERIFIED_RADIUS_M
                ),
                "reference_center_base_xy_m": NEAR_BASE_CENTER_M.tolist(),
                "distance_from_reference_mm": near_base_distance_m * 1000,
                "diagnostic_radius_mm": NEAR_BASE_RADIUS_M * 1000,
                "single_sample_reference_radius_mm": NEAR_BASE_VERIFIED_RADIUS_M * 1000,
                "finger_clearance_at_grasp_mm_observed": 23.0,
                "height_offset_m": None,
            }
        elif experimental_pitch66:
            zs = NEAR_BASE_ZS.copy()
            grasp_height_strategy = {
                "name": "experimental_pitch66_supervised",
                "evidence": "three supervised near-base lifts; measured height/direction requires independent trial",
                "physically_validated_at_requested_configuration": False,
                "reference_position_match": False,
                "experimental": True,
                "reference_center_base_xy_m": NEAR_BASE_CENTER_M.tolist(),
                "distance_from_reference_mm": near_base_distance_m * 1000,
                "height_offset_m": None,
            }
        else:
            zs, grasp_height_strategy = stage_zs(
                pitch, args.object_height_mm, id2_float
            )
        predicted_height_difference = predicted_finger_height_difference_mm(id2_float, pitch)
        confidence_reasons = []
        if not CORE_ID2_RANGE[0] <= id2 <= CORE_ID2_RANGE[1]:
            confidence_reasons.append("ID2/TCP correction outside calibrated core 500..655")
        if not OBSERVED_SUCCESS_ID2_RANGE[0] <= id2 <= OBSERVED_SUCCESS_ID2_RANGE[1]:
            confidence_reasons.append("ID2 outside observed success range 452..698")
        if not 45.0 <= pitch <= 55.2 and not near_base:
            confidence_reasons.append("grasp-height extrapolation outside pitch 45..55.2")
        if args.cube_edge_base_deg is None:
            confidence_reasons.append("cube edge direction not supplied; reference ID2 only")
        else:
            confidence_reasons.append("cube edge ID2 mapping validated at one grasp pose only")
        if not 0 <= id2 <= 1000:
            confidence_reasons.append("ID2 outside servo pulse range")

        automatic_safety_reasons = []
        if (not 45.0 <= pitch <= 55.2
                and not near_base and not experimental_pitch66):
            automatic_safety_reasons.append("grasp-height model outside calibrated pitch 45..55.2")
        elif experimental_pitch66:
            automatic_safety_reasons.append("grasp-height model outside calibrated pitch 45..55.2")
        if predicted_height_difference > MAX_AUTO_FINGER_HEIGHT_DIFFERENCE_MM:
            if grasp_height_strategy["name"] == "standard_height":
                automatic_safety_reasons.append(
                    f"predicted finger height difference {predicted_height_difference:.1f}mm "
                    "has no validated/adaptive close-height strategy"
                )
        if not OBSERVED_SUCCESS_ID2_RANGE[0] <= id2 <= OBSERVED_SUCCESS_ID2_RANGE[1]:
            automatic_safety_reasons.append("ID2 outside observed success range")
        if args.cube_edge_base_deg is None:
            automatic_safety_reasons.append("cube edge direction calibration missing")
        else:
            automatic_safety_reasons.append("cube edge ID2 mapping validated at one grasp pose only")
        if near_base:
            automatic_safety_reasons.append(
                "pitch66 near-base grasp requires supervised confirmation"
            )
        elif experimental_pitch66:
            automatic_safety_reasons.append(
                "pitch66 experimental grasp requires supervised confirmation"
            )

        stages = {}
        all_ok = True
        margins = []
        previous = HOME_PULSES
        max_step = 0
        for name in ("high", "near", "grasp", "lift"):
            position = [float(command_xy[0]), float(command_xy[1]), float(zs[name])]
            stage = {"target_fk_m": position, "pitch_deg": pitch}
            print(
                f"IK_CHECK pitch={pitch:.1f} stage={name}",
                file=sys.stderr, flush=True,
            )
            if not args.no_ik:
                ik = remote_ik(position, pitch)
                ik["attempts"] = 1
                if ik["returncode"] == 124:
                    print(
                        f"IK_RETRY pitch={pitch:.1f} stage={name} after timeout",
                        file=sys.stderr, flush=True,
                    )
                    ik = remote_ik(position, pitch)
                    ik["attempts"] = 2
                stage["ik"] = ik
                if ik["strict_ok"]:
                    print(
                        f"IK_OK pitch={pitch:.1f} stage={name} "
                        f"pulse={ik['raw_pulse_id6_to_id2']}",
                        file=sys.stderr, flush=True,
                    )
                    execute = ik["raw_pulse_id6_to_id2"][:4] + [id2]
                    stage["execute_pulse_id6_to_id2"] = execute
                    stage["joint_margin_pulse"] = pulse_margin(execute)
                    stage["max_step_from_previous_pulse"] = max(
                        abs(value - old) for value, old in zip(execute, previous)
                    )
                    margins.append(stage["joint_margin_pulse"])
                    max_step = max(max_step, stage["max_step_from_previous_pulse"])
                    previous = execute
                else:
                    all_ok = False
            stages[name] = stage

        selection_binding_matches = None
        if selection_report is not None:
            # ID2 changes empirical TCP correction and therefore the solved arm
            # pose. Never reuse an FK direction solution after those joints change.
            solved = stages.get("grasp", {}).get("execute_pulse_id6_to_id2", [])
            selection_binding_matches = (
                len(solved) == 5
                and solved[:4] == selection_report["base_pulses_id6_to_id3"]
                and solved[4] == selection_report["selected"]["id2"]
            )
            automatic_safety_reasons.append("minimum-rotation FK proposal requires physical inspection")
            if not selection_binding_matches:
                automatic_safety_reasons.append("edge selection grasp-pose binding changed; reselect ID2")

        automatic_execution_allowed = all_ok and not automatic_safety_reasons
        score = None
        if args.no_ik:
            all_ok = False
            automatic_execution_allowed = False
        elif all_ok:
            min_margin = min(margins)
            # Prefer joint margin, low finger-height split, then successful pitch anchors.
            pitch_penalty = min(abs(pitch - 55.2), abs(pitch - 45.0))
            extrapolation_penalty = 10 * len(confidence_reasons)
            score = (
                min_margin
                - predicted_height_difference
                - 0.5 * pitch_penalty
                - extrapolation_penalty
            )

        candidates.append({
            "pitch_deg": pitch,
            "cube_edge_selection_binding_matches": selection_binding_matches,
            "radial_yaw_deg": radial_yaw,
            "id2_float": id2_float,
            "id2_pulse": id2,
            "id2_anchor_fraction": fraction,
            "tcp_correction_m": correction.tolist(),
            "nominal_fk_xy_m": nominal_xy.tolist(),
            "command_fk_xy_m": command_xy.tolist(),
            "height_profile": zs,
            "grasp_height_strategy": grasp_height_strategy,
            "local_strategy": near_base,
            "experimental_strategy": experimental_pitch66,
            "predicted_finger_height_difference_mm": predicted_height_difference,
            "automatic_execution_allowed": automatic_execution_allowed,
            "automatic_safety_reasons": automatic_safety_reasons,
            "confidence": (
                "calibrated_core"
                if CORE_ID2_RANGE[0] <= id2 <= CORE_ID2_RANGE[1] and not confidence_reasons
                else "observed_extension"
                if OBSERVED_SUCCESS_ID2_RANGE[0] <= id2 <= OBSERVED_SUCCESS_ID2_RANGE[1]
                else "unvalidated_extrapolation"
            ),
            "confidence_reasons": confidence_reasons,
            "all_stages_strict_ik_ok": all_ok,
            "score": score,
            "max_path_step_pulse": max_step if all_ok else None,
            "stages": stages,
        })

    feasible = [candidate for candidate in candidates if candidate["all_stages_strict_ik_ok"]]
    valid = [candidate for candidate in feasible if candidate["automatic_execution_allowed"]]
    best = max(valid, key=lambda item: item["score"]) if valid else None
    best_feasible = max(feasible, key=lambda item: item["score"]) if feasible else None
    report = {
        "planner": "grid_grasp_v1",
        "scope": "28mm red block; reference orientation calibrated by A-E; pitch66 only near trial13",
        "input": {
            **input_description,
            "object_height_mm": args.object_height_mm,
            "object_direction_offset_deg": args.object_direction_offset_deg,
            "cube_edge_base_deg": args.cube_edge_base_deg,
            "gripper_parallel_edge": args.gripper_parallel_edge,
            "validated_id2_pulse": args.validated_id2_pulse if selection_report is None else None,
            "proposed_id2_pulse": args.validated_id2_pulse if selection_report is not None else None,
            "cube_edge_selection": str(args.cube_edge_selection) if args.cube_edge_selection else None,
            "edge_selection_policy": "either_edge_minimum_reference_travel" if selection_report else "manual_single_edge",
        },
        "model": {
            "fixed_point_base_xy_m": FIXED_POINT_BASE_XY_M.tolist(),
            "end_tcp_m": END_TCP_M.tolist(),
            "id2_anchor_range": [ID2_A, ID2_B],
            "pitch_height_anchor_range_deg": [45.0, 55.2],
        },
        "candidates": candidates,
        "best": best,
        "best_feasible_but_not_necessarily_safe": best_feasible,
        "servo_command_sent": False,
    }
    text = json.dumps(report, ensure_ascii=False, indent=2)
    print(text)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text + "\n", encoding="utf-8")
    if best:
        print(
            f"BEST pitch={best['pitch_deg']:.1f} ID2={best['id2_pulse']} "
            f"confidence={best['confidence']} score={best['score']:.1f}",
            file=sys.stderr,
        )
        return 0
    if args.no_ik:
        print("OFFLINE candidates generated; strict IK not checked", file=sys.stderr)
        return 0
    if best_feasible:
        print(
            "STRICT IK plans exist, but automatic safety gates rejected all; "
            "inspect best_feasible_but_not_necessarily_safe",
            file=sys.stderr,
        )
        return 3
    print("NO complete strict-IK staged plan", file=sys.stderr)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
