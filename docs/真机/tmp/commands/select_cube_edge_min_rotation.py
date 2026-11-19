#!/usr/bin/env python3
"""Read-only cube-edge/FK wrist proposal, never motion authorization.

Screen both unoriented XY edge groups. Among candidates satisfying angular,
ID2-range and tip-height screening limits, minimize wrist travel from an
explicit reference (default neutral 500), then angular error. Changing ID2
requires TCP/IK replanning and inspection; this program cannot authorize motion.
"""
from __future__ import annotations

import argparse
import csv
import io
import json
import math
import os
from pathlib import Path
import shlex
import subprocess
import sys

HERE = Path(__file__).resolve().parent


def angle_error(a: float, b: float) -> float:
    return abs((a - b + 90.0) % 180.0 - 90.0)


def select_candidates(rows, edges, *, reference=500, error_limit=3.0,
                      safe_min=452, safe_max=698, opening_span_mm=62.0,
                      height_limit_mm=12.0):
    """Pure screening/ranking. Height is model-only, not measured clearance."""
    if (len(edges) != 2 or not all(math.isfinite(x) for x in edges)
            or abs(angle_error(*edges) - 90.0) > 5.0):
        raise ValueError("two approximately perpendicular finite edges required")
    if (not 0 <= safe_min <= safe_max <= 1000 or not 0 <= reference <= 1000
            or not 0 < error_limit <= 10 or not opening_span_mm > 0
            or not height_limit_mm > 0
            or not all(math.isfinite(x) for x in
                       (error_limit, opening_span_mm, height_limit_mm))):
        raise ValueError("invalid screening limits")
    candidates = [[] for _ in edges]
    for row in rows:
        pulse = row["id2"]
        direction = row["direction_deg"]
        opening_z = row["opening_z"]
        if (not isinstance(pulse, int) or not 0 <= pulse <= 1000
                or not math.isfinite(direction) or not math.isfinite(opening_z)
                or abs(opening_z) > 1.000001):
            raise ValueError("invalid FK row")
        height = opening_span_mm * abs(opening_z)
        for index, edge in enumerate(edges):
            error = angle_error(direction, edge)
            reasons = []
            if error > error_limit:
                reasons.append("direction_error_exceeds_limit")
            if not safe_min <= pulse <= safe_max:
                reasons.append("outside_screened_id2_range")
            if height > height_limit_mm:
                reasons.append("modeled_tip_height_difference_exceeds_limit")
            candidates[index].append({
                "edge_index": index, "edge_deg": edge % 180.0,
                "id2": pulse, "direction_deg": direction % 180.0,
                "direction_error_deg": error,
                "travel_from_reference_pulse": abs(pulse - reference),
                "modeled_tip_height_difference_mm": height,
                "screening_passed": not reasons, "rejection_reasons": reasons,
            })

    def cost(item):
        return (item["travel_from_reference_pulse"],
                item["direction_error_deg"],
                item["modeled_tip_height_difference_mm"], item["id2"])

    summaries, feasible = [], []
    for index, items in enumerate(candidates):
        accepted = [item for item in items if item["screening_passed"]]
        feasible.extend(accepted)
        best = min(accepted, key=cost) if accepted else None
        closest = min(items, key=lambda item: item["direction_error_deg"]) if items else None
        summaries.append({"edge_index": index, "edge_deg": edges[index] % 180.0,
                          "feasible_count": len(accepted), "best": best,
                          "closest_diagnostic_only": closest})
    return {
        "schema": "cube-edge-min-rotation-selection-v2",
        "selection_policy": "screen_limits_then_minimum_reference_travel_then_error",
        "reference_id2_pulse": reference,
        "edge_candidates_base_deg": [edge % 180.0 for edge in edges],
        "screening_limits": {"max_direction_error_deg": error_limit,
                             "id2_range": [safe_min, safe_max],
                             "opening_span_mm": opening_span_mm,
                             "max_modeled_tip_height_difference_mm": height_limit_mm},
        "candidates": summaries,
        "selected": min(feasible, key=cost) if feasible else None,
        "direction_relation": "FK R[:,1] XY projection parallel to either cube edge group",
        "physical_axis_convention": "requires calibration; visual gripper body is not necessarily closing axis",
        "execution_allowed": False, "servo_command_sent": False,
        "requires": ["recompute_ID2_dependent_TCP_and_complete_IK",
                     "bind_selection_to_exact_grasp_pulses",
                     "check_path_clearance_and_fresh_scene",
                     "operator_pregrasp_inspection",
                     "place_then_release_then_home"],
    }


def validate_proposal(report):
    """Fail closed when consuming a read-only proposal in another planner."""
    if (report.get("schema") != "cube-edge-min-rotation-selection-v2"
            or report.get("servo_command_sent") is not False
            or report.get("execution_allowed") is not False):
        raise ValueError("not a read-only v2 proposal")
    arm = report.get("base_pulses_id6_to_id3")
    if (not isinstance(arm, list) or len(arm) != 4
            or any(type(x) is not int or not 0 <= x <= 1000 for x in arm)):
        raise ValueError("invalid exact grasp-pose binding")
    limits = report["screening_limits"]
    # Recompute from original FK rows, not selected pulse or safety claims.
    expected = select_candidates(
        report["fk_rows"], report["edge_candidates_base_deg"],
        reference=report["reference_id2_pulse"],
        error_limit=limits["max_direction_error_deg"],
        safe_min=limits["id2_range"][0], safe_max=limits["id2_range"][1],
        opening_span_mm=limits["opening_span_mm"],
        height_limit_mm=limits["max_modeled_tip_height_difference_mm"])
    if expected["selected"] is None or report.get("selected") != expected["selected"]:
        raise ValueError("selected edge/pulse does not match FK screening and ranking")
    # These are conservative screening defaults, not user-overridable execution limits.
    if (limits["id2_range"][0] < 452 or limits["id2_range"][1] > 698
            or limits["max_direction_error_deg"] > 3.0
            or limits["max_modeled_tip_height_difference_mm"] > 12.0
            or limits["opening_span_mm"] != 62.0):
        raise ValueError("proposal relaxes conservative screening limits")
    return report["selected"]


# Executes only an FK service; no servo publisher exists in remote payload.
REMOTE = r'''
import json, math, rclpy
from kinematics_msgs.srv import SetJointValue
config = json.loads(__CONFIG__)
rclpy.init()
node = rclpy.create_node("cube_edge_wrist_readonly")
client = node.create_client(SetJointValue, "/kinematics/set_joint_value_target")
rows = []
try:
    if not client.wait_for_service(timeout_sec=8):
        raise RuntimeError("FK service unavailable")
    for pulse in config["pulses"]:
        request = SetJointValue.Request()
        request.joint_value = [float(x) for x in config["arm"] + [pulse]]
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=8)
        if not future.done() or future.result() is None or not future.result().solution:
            raise RuntimeError("FK failed for pulse %s" % pulse)
        q = future.result().pose.orientation
        x, y, z, w = q.x, q.y, q.z, q.w
        norm = math.sqrt(x*x+y*y+z*z+w*w)
        if not math.isfinite(norm) or norm < 1e-10:
            raise RuntimeError("invalid FK quaternion")
        x, y, z, w = x/norm, y/norm, z/norm, w/norm
        ox, oy, oz = 2*(x*y-z*w), 1-2*(x*x+z*z), 2*(y*z+x*w)
        if math.hypot(ox, oy) < 1e-8:
            continue
        rows.append({"id2": pulse, "direction_deg": math.degrees(math.atan2(oy,ox)) % 180,
                     "opening_z": oz})
    print("__FK_ROWS__" + json.dumps(rows, allow_nan=False), flush=True)
finally:
    node.destroy_node()
    rclpy.shutdown()
'''


def query_fk(arm, pulses):
    import base64
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
    config = json.dumps({"arm": arm, "pulses": pulses})
    payload = REMOTE.replace("__CONFIG__", repr(config))
    encoded = base64.b64encode(payload.encode()).decode()
    shell = ("export ROS_DOMAIN_ID=100; source /opt/ros/humble/setup.zsh; "
             "source /home/ubuntu/ros2_ws/install/setup.zsh; "
             "python3 -c " + shlex.quote(
                 "import base64;exec(base64.b64decode(" + repr(encoded) + "))"))
    remote = "docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc " + shlex.quote(shell)
    result = subprocess.run(
        ["sshpass", "-e", "ssh", "-T", "-o", "StrictHostKeyChecking=no",
         "-o", "ConnectTimeout=10", ROBOT_SSH_TARGET, remote],
        env=dict(os.environ, SSHPASS=ARM_SSH_PASSWORD), capture_output=True,
        text=True, timeout=300, check=False)
    if result.returncode:
        raise RuntimeError("read-only FK query failed: " + result.stderr[-1500:])
    lines = [line[len("__FK_ROWS__"):] for line in result.stdout.splitlines()
             if line.startswith("__FK_ROWS__")]
    if len(lines) != 1:
        raise RuntimeError("missing or ambiguous FK result")
    rows = json.loads(lines[0])
    if not rows:
        raise RuntimeError("no usable FK axes")
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base-pulses", nargs=4, type=int, required=True)
    parser.add_argument("--edge-deg", nargs=2, type=float, required=True)
    parser.add_argument("--reference-id2-pulse", type=int, default=500,
                        help="planning reference, normally neutral 500; not necessarily current wrist")
    parser.add_argument("--id2-min", type=int, default=0, help="FK scan only")
    parser.add_argument("--id2-max", type=int, default=1000, help="FK scan only")
    parser.add_argument("--id2-step", type=int, default=5)
    parser.add_argument("--safe-id2-min", type=int, default=452)
    parser.add_argument("--safe-id2-max", type=int, default=698)
    parser.add_argument("--max-direction-error-deg", type=float, default=3.0)
    parser.add_argument("--opening-span-mm", type=float, default=62.0)
    parser.add_argument("--max-tip-height-difference-mm", type=float, default=12.0)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    kwargs = dict(reference=args.reference_id2_pulse,
                  error_limit=args.max_direction_error_deg,
                  safe_min=args.safe_id2_min, safe_max=args.safe_id2_max,
                  opening_span_mm=args.opening_span_mm,
                  height_limit_mm=args.max_tip_height_difference_mm)
    try:
        select_candidates([], args.edge_deg, **kwargs)
        if (any(not 0 <= pulse <= 1000 for pulse in args.base_pulses)
                or not 0 <= args.id2_min <= args.id2_max <= 1000
                or args.id2_step < 1):
            raise ValueError("invalid FK scan pulse range")
    except ValueError as exc:
        parser.error(str(exc))
    paths = ([args.output, args.output.with_suffix(".csv")] if args.output else [])
    if any(path.exists() for path in paths):
        parser.error("refuse to overwrite existing output")
    pulses = set(range(args.id2_min, args.id2_max + 1, args.id2_step))
    if args.id2_min <= args.reference_id2_pulse <= args.id2_max:
        pulses.add(args.reference_id2_pulse)
    rows = query_fk(args.base_pulses, sorted(pulses))
    report = select_candidates(rows, args.edge_deg, **kwargs)
    report["base_pulses_id6_to_id3"] = args.base_pulses
    report["fk_rows"] = rows
    report["binding"] = "valid only for supplied four grasp joints; reselect after replanning"
    text = json.dumps(report, indent=2, allow_nan=False) + "\n"
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text, encoding="utf-8")
        buffer = io.StringIO()
        writer = csv.DictWriter(buffer, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
        args.output.with_suffix(".csv").write_text(buffer.getvalue(), encoding="utf-8")
    print(text, end="")
    return 0 if report["selected"] is not None else 3


if __name__ == "__main__":
    raise SystemExit(main())
