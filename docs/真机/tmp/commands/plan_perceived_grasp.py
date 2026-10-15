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
        "--object-direction-offset-deg", "0",
    ]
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
            "perceived_yaw_base_deg_diagnostic_only": yaw,
            "diagnostic_reference_yaw_deg": args.diagnostic_reference_yaw_deg,
            "diagnostic_axis_error_deg": axis_error,
            "accepted": True,
            "reference_source": "operator or fixture confirms calibrated A-E orientation",
            "planner_direction_offset_deg": 0.0,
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
