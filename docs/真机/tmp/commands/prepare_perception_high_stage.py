#!/usr/bin/env python3
"""Validate a perception grasp plan and emit a non-executable high-stage manifest.

This program never connects to ROS and never publishes servo commands. Output
is an immutable review artifact, not motion authorization.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

HOME_ID6_TO_ID2 = [500, 600, 825, 110, 500]
OPEN_GRIPPER_ID1 = 300


def reject(message: str) -> None:
    raise SystemExit(f"reject: {message}")


def canonical_hash(value: dict) -> str:
    payload = json.dumps(
        value, ensure_ascii=False, sort_keys=True, separators=(",", ":")
    ).encode("utf-8")
    return hashlib.sha256(payload).hexdigest()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--plan", required=True, type=Path)
    ap.add_argument("--output", required=True, type=Path)
    ap.add_argument("--max-home-to-high-step", type=int, default=300)
    args = ap.parse_args()

    report = json.loads(args.plan.read_text(encoding="utf-8"))
    if report.get("schema") != "perception-grasp-plan-v1":
        reject("unsupported report schema")
    if report.get("servo_command_sent") is not False:
        reject("source report is not explicitly read-only")

    perception = report.get("perception", {})
    if perception.get("unverified", True):
        reject("base-frame perception is unverified")
    if perception.get("endpoint_captured_with_stable_home") is not True:
        reject("endpoint was not captured during stable-home perception sampling")
    if perception.get("endpoint_source") != "input_report.arm_state captured FK":
        reject("endpoint source is not report-captured FK")
    center = perception.get("center_base_corrected_m")
    if not isinstance(center, list) or len(center) != 3:
        reject("validated corrected center missing")
    correction = perception.get("plane_correction") or {}
    if not correction.get("validation_accepted", False):
        reject("plane correction is not validated")
    endpoint_check = correction.get("endpoint_check") or {}
    if not endpoint_check:
        reject("plane correction endpoint binding was not checked")
    if endpoint_check.get("position_error_m", float("inf")) > endpoint_check.get(
            "position_limit_m", -1.0):
        reject("plane correction endpoint position mismatch")
    if endpoint_check.get("orientation_error_deg", float("inf")) > endpoint_check.get(
            "orientation_limit_deg", -1.0):
        reject("plane correction endpoint orientation mismatch")

    direction = report.get("direction_gate", {})
    if direction.get("direction_automated") is not False:
        reject("unexpected direction mode")
    if direction.get("reference_orientation_confirmed") is not True:
        reject("reference orientation not explicitly confirmed")

    if report.get("planner_returncode") != 0:
        reject("planner did not return an automatically safe plan")
    plan = report.get("plan", {})
    best = plan.get("best")
    if not best:
        reject("planner best is missing")
    if not best.get("automatic_execution_allowed", False):
        reject("planner automatic safety gate rejected plan")
    if not best.get("all_stages_strict_ik_ok", False):
        reject("not all stages passed strict IK")

    high = best.get("stages", {}).get("high", {})
    ik = high.get("ik", {})
    pulses = high.get("execute_pulse_id6_to_id2")
    if not ik.get("strict_ok", False):
        reject("high strict IK failed")
    if not isinstance(pulses, list) or len(pulses) != 5:
        reject("invalid high pulse vector")
    if any(not isinstance(value, int) or not 0 <= value <= 1000 for value in pulses):
        reject("high pulse outside servo range")
    max_step = max(abs(value - home) for value, home in zip(pulses, HOME_ID6_TO_ID2))
    if max_step > args.max_home_to_high_step:
        reject(
            f"home-to-high step {max_step} > {args.max_home_to_high_step} pulses"
        )

    manifest = {
        "schema": "perception-high-stage-review-v1",
        "source_plan": str(args.plan),
        "source_plan_sha256": canonical_hash(report),
        "input_center_base_corrected_m": center,
        "selected": {
            "pitch_deg": best["pitch_deg"],
            "id2_pulse": best["id2_pulse"],
            "predicted_finger_height_difference_mm": best[
                "predicted_finger_height_difference_mm"
            ],
            "high_target_fk_m": high["target_fk_m"],
            "high_pulse_id6_to_id2": pulses,
            "home_to_high_max_step_pulse": max_step,
        },
        "required_start_state": {
            "id6_to_id2": HOME_ID6_TO_ID2,
            "id1": OPEN_GRIPPER_ID1,
            "pulse_tolerance": 8,
        },
        "gates": {
            "frame_verified": perception.get("frame_verified") is True,
            "plane_correction_validated": True,
            "plane_correction_endpoint_bound": True,
            "endpoint_captured_during_stable_home_sampling": True,
            "reference_orientation_confirmed": True,
            "direction_automated": False,
            "all_stages_strict_ik_ok": True,
            "automatic_execution_allowed": True,
        },
        "limitations": {
            "plane_correction_view": "home endpoint only",
            "corrected_base_reperception_after_high_supported": False,
            "high_view_allowed_use": "diagnostic object-presence/RGB stability only",
        },
        "execution_enabled": False,
        "motion_command_available": False,
        "servo_command_sent": False,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(manifest, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
