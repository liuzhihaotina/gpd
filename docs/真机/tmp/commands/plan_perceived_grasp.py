#!/usr/bin/env python3
"""Bridge a base-frame perception report into the read-only grasp planner.

V1 automates position only. Object orientation must be physically constrained to
the already-validated reference orientation. Perceived PCA yaw is diagnostic
because the nearly square silhouette may swap axes by about 90 degrees.
No servo command is published.
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path

REFERENCE_YAW_BASE_DEG = None


def axis_difference_deg(value: float, reference: float) -> float:
    return abs((value - reference + 90.0) % 180.0 - 90.0)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base-report", required=True, type=Path)
    parser.add_argument("--planner", type=Path,
                        default=Path(__file__).with_name("plan_grid_grasp.py"))
    parser.add_argument("--object-height-mm", type=float, default=28.0)
    parser.add_argument("--reference-orientation-confirmed", action="store_true",
                        help="operator/fixture confirms the calibrated A-E block orientation")
    parser.add_argument("--diagnostic-reference-yaw-deg", type=float,
                        help="optional: report visual axis error, never drives ID2")
    parser.add_argument("--object-direction-offset-deg", type=float, default=0.0,
                        help="legacy manual angle; rejected for cube direction planning")
    parser.add_argument("--cube-edge-base-deg", type=float,
                        help="selected cube XY edge angle in robot base frame")
    parser.add_argument("--gripper-parallel-edge", action="store_true",
                        help="physical confirmation: gripper direction is parallel to selected edge")
    parser.add_argument("--validated-id2-pulse", type=int,
                        help="ID2 pulse physically validated for selected edge relation")
    parser.add_argument("--cube-edge-selection", type=Path,
                        help="read-only minimum-rotation proposal; not physical validation")
    parser.add_argument("--allow-experimental-pitch66", action="store_true",
                        help="allow pitch66 outside trial13 local scope; supervised only")
    parser.add_argument("--allow-experimental-unknown-height", action="store_true",
                        help="allow measured non-28mm height in pitch66 diagnostics")
    parser.add_argument("--no-ik", action="store_true")
    parser.add_argument("--pitches", type=float, nargs="+",
                        help="explicit pitch candidates for a diagnostic plan")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()

    perception = json.loads(args.base_report.read_text(encoding="utf-8"))
    if perception.get("unverified", True):
        raise SystemExit("reject: perception base report is unverified")
    corrected_center = perception.get("center_base_corrected_m")
    correction = perception.get("plane_correction")
    if not isinstance(corrected_center, list) or len(corrected_center) != 3:
        raise SystemExit("reject: no validated center_base_corrected_m")
    if not correction or not correction.get("validation_accepted", False):
        raise SystemExit("reject: perception plane correction missing or unvalidated")
    center = corrected_center
    if not args.reference_orientation_confirmed:
        raise SystemExit(
            "reject: V1 direction is not automated; require "
            "--reference-orientation-confirmed"
        )
    cube_args = (
        args.cube_edge_base_deg is not None,
        args.gripper_parallel_edge,
        args.validated_id2_pulse is not None,
    )
    selection = None
    if args.cube_edge_selection:
        if any(cube_args):
            raise SystemExit("reject: selection proposal conflicts with manual direction flags")
        from select_cube_edge_min_rotation import validate_proposal
        selection = json.loads(args.cube_edge_selection.read_text(encoding="utf-8"))
        validate_proposal(selection)
        args.cube_edge_base_deg = selection["selected"]["edge_deg"]
        args.gripper_parallel_edge = True  # Requested relation only.
    elif not all(cube_args):
        raise SystemExit(
            "reject: cube planning requires edge angle, parallel-edge confirmation, "
            "and validated ID2 pulse, or a read-only edge-selection proposal"
        )
    if args.object_direction_offset_deg != 0.0:
        raise SystemExit(
            "reject: legacy direction offset cannot drive cube ID2; use explicit edge calibration"
        )
    yaw = float(perception["object_yaw_base_deg"])
    axis_error = (
        axis_difference_deg(yaw, args.diagnostic_reference_yaw_deg)
        if args.diagnostic_reference_yaw_deg is not None else None
    )

    command = [
        sys.executable, str(args.planner),
        "--base-x-m", str(center[0]),
        "--base-y-m", str(center[1]),
        "--object-height-mm", str(args.object_height_mm),
        "--object-direction-offset-deg", str(args.object_direction_offset_deg),
    ]
    if selection is not None:
        command.extend(["--cube-edge-selection", str(args.cube_edge_selection)])
    else:
        command.extend([
            "--cube-edge-base-deg", str(args.cube_edge_base_deg),
            "--validated-id2-pulse", str(args.validated_id2_pulse),
            "--gripper-parallel-edge",
        ])
    if args.allow_experimental_pitch66:
        command.append("--allow-experimental-pitch66")
    if args.allow_experimental_unknown_height:
        command.append("--allow-experimental-unknown-height")
    if args.no_ik:
        command.append("--no-ik")
    if args.pitches:
        command.extend(["--pitches", *(str(value) for value in args.pitches)])
    result = subprocess.run(command, capture_output=True, text=True, check=False)
    if not result.stdout.strip():
        print(result.stderr, file=sys.stderr)
        raise SystemExit(result.returncode or 2)
    planner_report = json.loads(result.stdout)
    output = {
        "schema": "perception-grasp-plan-v1",
        "perception": perception,
        "direction_gate": {
            "direction_automated": False,
            "reference_orientation_confirmed": True,
            "object_shape": "cube",
            "cube_edge_base_deg": args.cube_edge_base_deg,
            "gripper_parallel_edge": args.gripper_parallel_edge,
            "validated_id2_pulse": args.validated_id2_pulse,
            "proposed_id2_pulse": selection["selected"]["id2"] if selection else None,
            "edge_selection_policy": "either_edge_minimum_reference_travel" if selection else "manual_single_edge",
            "mapping_scope": "FK proposal only; physical inspection required" if selection else "one physically confirmed grasp pose; supervised only",
            "manual_fixture_direction_offset_deg": args.object_direction_offset_deg,
            "manual_fixture_direction_confirmed": args.object_direction_offset_deg != 0.0,
            "unknown_height_experiment": args.allow_experimental_unknown_height,
            "perceived_yaw_base_deg_diagnostic_only": yaw,
            "diagnostic_reference_yaw_deg": args.diagnostic_reference_yaw_deg,
            "diagnostic_axis_error_deg": axis_error,
            "accepted": selection is None,
            "reference_source": "read-only two-edge FK selection" if selection else "explicit cube edge plus physical gripper-parallel confirmation",
            "planner_direction_offset_deg": args.object_direction_offset_deg,
            "center_source": "center_base_corrected_m",
            "plane_correction": correction,
        },
        "plan": planner_report,
        "planner_returncode": result.returncode,
        "servo_command_sent": False,
    }
    text = json.dumps(output, ensure_ascii=False, indent=2) + "\n"
    print(text, end="")
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text, encoding="utf-8")
    if result.stderr:
        print(result.stderr, file=sys.stderr, end="")
    return result.returncode


if __name__ == "__main__":
    raise SystemExit(main())
