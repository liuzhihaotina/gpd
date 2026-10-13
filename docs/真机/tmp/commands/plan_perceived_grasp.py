#!/usr/bin/env python3
"""Bridge a base-frame perception report into the read-only grasp planner.

V1 accepts only the already-validated block orientation. It validates the
perceived yaw modulo 180 degrees but passes direction offset 0 to the planner.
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
    parser.add_argument("--reference-yaw-deg", type=float, required=True,
                        help="base-frame axis from a physically verified reference image")
    parser.add_argument("--max-axis-error-deg", type=float, default=8.0)
    parser.add_argument("--no-ik", action="store_true")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()

    perception = json.loads(args.base_report.read_text(encoding="utf-8"))
    if perception.get("unverified", True):
        raise SystemExit("reject: perception base report is unverified")
    center = perception.get("center_base_m")
    if not isinstance(center, list) or len(center) != 3:
        raise SystemExit("reject: invalid center_base_m")
    yaw = float(perception["object_yaw_base_deg"])
    axis_error = axis_difference_deg(yaw, args.reference_yaw_deg)
    if axis_error > args.max_axis_error_deg:
        raise SystemExit(
            f"reject: object axis error {axis_error:.2f}deg > "
            f"{args.max_axis_error_deg:.2f}deg; V1 supports reference orientation only"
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
    result = subprocess.run(command, capture_output=True, text=True, check=False)
    if not result.stdout.strip():
        print(result.stderr, file=sys.stderr)
        raise SystemExit(result.returncode or 2)
    planner_report = json.loads(result.stdout)
    output = {
        "schema": "perception-grasp-plan-v1",
        "perception": perception,
        "direction_gate": {
            "reference_yaw_base_deg": args.reference_yaw_deg,
            "perceived_yaw_base_deg": yaw,
            "axis_error_deg": axis_error,
            "accepted": True,
            "reference_source": "explicit physically verified input",
            "planner_direction_offset_deg": 0.0,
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
