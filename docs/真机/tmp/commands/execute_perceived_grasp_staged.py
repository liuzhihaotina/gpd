#!/usr/bin/env python3
"""Run one feedback-checked stage from a validated perception grasp plan.

Default mode is preflight only. --execute publishes exactly one stage. Run
transfer, near, grasp, close, and lift as separate commands with physical
inspection between commands.
"""
from __future__ import annotations

import argparse
import base64
import json
import math
import os
import shlex
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

HOME = {6: 500, 5: 600, 4: 825, 3: 110, 2: 500}
OPEN = 300
DEFAULT_CLOSE = 550
STAGE_TO_PLAN = {"transfer": "high", "near": "near", "grasp": "grasp", "lift": "lift"}


def reject(message: str):
    raise SystemExit(f"reject: {message}")


def arm_map(values) -> dict[int, int]:
    if not isinstance(values, list) or len(values) != 5:
        reject("invalid ID6..ID2 pulse vector")
    result = dict(zip((6, 5, 4, 3, 2), [int(v) for v in values]))
    if any(not 0 <= value <= 1000 for value in result.values()):
        reject("arm pulse outside 0..1000")
    return result


def validate_plan(report: dict, accept_known_height_fallback: bool = False,
                  supervised_near_base: bool = False,
                  supervised_experimental_pitch66: bool = False,
                  supervised_experimental_unknown_height: bool = False,
                  confirm_current_reference_orientation: bool = False):
    if report.get("schema") != "perception-grasp-plan-v1":
        reject("unsupported plan schema")
    if report.get("servo_command_sent") is not False:
        reject("plan is not explicitly read-only")
    perception = report.get("perception", {})
    if perception.get("unverified", True):
        reject("perception base report unverified")
    if perception.get("endpoint_captured_with_stable_home") is not True:
        reject("endpoint was not captured during stable-home sampling")
    if perception.get("endpoint_source") != "input_report.arm_state captured FK":
        reject("endpoint source is not report-captured FK")
    height_validation = perception.get("height_validation", {})
    if (height_validation.get("mode") == "known_object_height_only"
            and not accept_known_height_fallback):
        reject(
            "plan uses known-height fallback; require "
            "--accept-known-height-fallback after confirming 28mm red block"
        )
    correction = perception.get("plane_correction") or {}
    if correction.get("validation_accepted") is not True:
        reject("plane correction unvalidated")
    direction = report.get("direction_gate", {})
    if direction.get("mapping_scope") == "FK proposal only; physical inspection required":
        reject("minimum-rotation FK proposal is review-only, not motion authorization")
    if direction.get("reference_orientation_confirmed") is not True:
        reject("reference object orientation not confirmed")
    if direction.get("direction_automated") is not False:
        reject("unexpected direction mode")
    if direction.get("object_shape") != "cube":
        reject("cube shape metadata missing")
    if not isinstance(direction.get("cube_edge_base_deg"), (int, float)):
        reject("selected cube edge angle missing")
    if direction.get("gripper_parallel_edge") is not True:
        reject("physical gripper-parallel-edge confirmation missing")
    if not isinstance(direction.get("validated_id2_pulse"), int):
        reject("physically validated ID2 pulse missing")
    plan = report.get("plan", {})
    supervised_unknown = supervised_experimental_unknown_height
    if supervised_near_base or supervised_experimental_pitch66 or supervised_unknown:
        if not confirm_current_reference_orientation:
            reject("supervised pitch66 trial requires confirmation of current block orientation")
        candidates = [
            candidate for candidate in plan.get("candidates", [])
            if (candidate.get("local_strategy") or candidate.get("experimental_strategy"))
            and candidate.get("pitch_deg") == 66.0
            and candidate.get("all_stages_strict_ik_ok")
        ]
        if len(candidates) != 1:
            reject("expected exactly one complete supervised pitch66 candidate")
        best = candidates[0]
        strategy = best.get("grasp_height_strategy", {})
        if supervised_experimental_pitch66 or supervised_unknown:
            if strategy.get("name") != "experimental_pitch66_supervised":
                reject("not experimental pitch66 strategy")
            if not best.get("experimental_strategy"):
                reject("candidate is not marked experimental")
        else:
            if strategy.get("name") != "trial13_near_base_pitch66":
                reject("not trial13 pitch66 strategy")
            distance = strategy.get("distance_from_reference_mm", float("inf"))
            if (not isinstance(distance, (int, float)) or not math.isfinite(distance)
                    or not 1 < distance <= 5):
                reject("near-base supervised trial outside unverified diagnostic area")
        object_height = float(plan.get("input", {}).get("object_height_mm", 0.0))
        if supervised_unknown:
            if not 10.0 <= object_height <= 60.0:
                reject("unknown-height experiment requires measured height in 10..60mm")
            if perception.get("height_validation", {}).get("mode") != "registered_top_depth":
                reject("unknown-height experiment requires registered top depth")
            if perception.get("height_validation", {}).get("object_height_prior_used") is not False:
                reject("unknown-height experiment requires no height prior")
        elif object_height != 28.0:
            reject("pitch66 strategy requires measured 28mm red block")
        center = plan.get("input", {}).get("center_base_m")
        observed = perception.get("center_base_corrected_m")
        if (not isinstance(center, list) or not isinstance(observed, list)
                or len(center) != 2 or len(observed) != 3
                or any(not math.isfinite(float(value)) for value in center + observed)
                or math.dist(center, observed[:2]) > 1e-6):
            reject("plan center differs from validated perception center")
        expected_reasons = []
        if supervised_unknown:
            expected_reasons.append("grasp-height model outside calibrated pitch 45..55.2")
            expected_reasons.append("ID2 outside observed success range")
            expected_reasons.append("object direction model not physically validated")
            expected_reasons.append("pitch66 experimental grasp requires supervised confirmation")
        elif supervised_experimental_pitch66:
            expected_reasons.append("grasp-height model outside calibrated pitch 45..55.2")
            if best.get("id2_pulse", 500) < 452 or best.get("id2_pulse", 500) > 698:
                expected_reasons.append("ID2 outside observed success range")
            if report.get("direction_gate", {}).get(
                    "manual_fixture_direction_confirmed") is True:
                expected_reasons.append("object direction model not physically validated")
            if direction.get("mapping_scope") == "one physically confirmed grasp pose; supervised only":
                expected_reasons.append("cube edge ID2 mapping validated at one grasp pose only")
            expected_reasons.append("pitch66 experimental grasp requires supervised confirmation")
        else:
            expected_reasons.append("pitch66 near-base grasp requires supervised confirmation")
        if best.get("automatic_safety_reasons") != expected_reasons:
            reject("additional planner safety rejection")
        height_mode = perception.get("height_validation", {}).get("mode")
        if height_mode != "registered_top_depth":
            if not (height_mode == "known_object_height_only"
                    and accept_known_height_fallback):
                reject("supervised pitch66 trial requires registered top depth or explicit known-height fallback")
        if any(s.get("joint_margin_pulse", 0) < 60
               for s in best.get("stages", {}).values()):
            reject("supervised pitch66 joint margin below 60 pulses")
    else:
        if report.get("planner_returncode") != 0:
            reject("planner did not return an allowed plan")
        best = plan.get("best")
        if not best or not best.get("automatic_execution_allowed", False):
            reject("planner best missing or not execution-allowed")
    if not best.get("all_stages_strict_ik_ok", False):
        reject("not all stages passed strict IK")
    if best.get("id2_pulse") != direction.get("validated_id2_pulse"):
        reject("planner ID2 differs from physically validated cube-edge ID2")
    for name in ("high", "near", "grasp", "lift"):
        stage = best.get("stages", {}).get(name, {})
        if not stage.get("ik", {}).get("strict_ok", False):
            reject(f"{name}: strict IK missing/failed")
        arm_map(stage.get("execute_pulse_id6_to_id2"))
    return best


def make_spec(best: dict, stage: str, close_pulse: int, tolerance: int,
              duration: float) -> dict:
    stages = best["stages"]
    arms = {name: arm_map(stages[plan_name]["execute_pulse_id6_to_id2"])
            for name, plan_name in STAGE_TO_PLAN.items()}
    if stage == "transfer":
        expected, target = {**HOME, 1: OPEN}, {**arms["transfer"], 1: OPEN}
        command_ids = [6, 5, 4, 3, 2]
    elif stage == "near":
        expected, target = {**arms["transfer"], 1: OPEN}, {**arms["near"], 1: OPEN}
        command_ids = [6, 5, 4, 3, 2]
    elif stage == "grasp":
        expected, target = {**arms["near"], 1: OPEN}, {**arms["grasp"], 1: OPEN}
        command_ids = [6, 5, 4, 3, 2]
    elif stage == "close":
        expected, target = {**arms["grasp"], 1: OPEN}, {**arms["grasp"], 1: close_pulse}
        command_ids = [1]
    elif stage == "lift":
        expected = {**arms["grasp"], 1: close_pulse}
        target = {**arms["lift"], 1: close_pulse}
        command_ids = [6, 5, 4, 3, 2]
    elif stage == "place":
        expected = {**arms["lift"], 1: close_pulse}
        target = {**arms["grasp"], 1: close_pulse}
        command_ids = [6, 5, 4, 3, 2]
    elif stage == "open":
        expected = {**arms["grasp"], 1: close_pulse}
        target = {**arms["grasp"], 1: OPEN}
        command_ids = [1]
    elif stage == "retreat":
        expected = {**arms["grasp"], 1: OPEN}
        target = {**arms["transfer"], 1: OPEN}
        command_ids = [6, 5, 4, 3, 2]
    elif stage == "home":
        expected = {**arms["transfer"], 1: OPEN}
        target = {**HOME, 1: OPEN}
        command_ids = [6, 5, 4, 3, 2]
    else:
        reject(f"unsupported stage {stage}")
    return {
        "stage": stage,
        "expected": {str(k): v for k, v in expected.items()},
        "target": {str(k): v for k, v in target.items()},
        "command_ids": command_ids,
        "tolerance": tolerance,
        "duration": duration if stage != "close" else min(duration, 2.0),
    }


def run_inner(spec: dict) -> int:
    import rclpy
    from kinematics_msgs.srv import GetRobotPose
    from servo_controller_msgs.msg import ServoPosition, ServosPosition, ServoStateList

    expected = {int(k): int(v) for k, v in spec["expected"].items()}
    target = {int(k): int(v) for k, v in spec["target"].items()}
    command_ids = [int(v) for v in spec["command_ids"]]
    tolerance = int(spec["tolerance"])
    duration = float(spec["duration"])

    rclpy.init()
    node = rclpy.create_node(f"perception_grasp_stage_{spec['stage']}")
    publisher = node.create_publisher(ServosPosition, "/servo_controller", 1)
    node.create_subscription(
        ServoStateList, "/controller_manager/servo_states",
        lambda message: states.update({int(item.id): int(item.position)
                                       for item in message.servo_state}), 10,
    )
    fk = node.create_client(GetRobotPose, "/kinematics/get_current_pose")
    states: dict[int, int] = {}

    def collect(seconds=8.0):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            if all(states.get(sid) is not None for sid in range(1, 7)):
                return
        raise RuntimeError("servo feedback incomplete")

    def pose(label):
        if not fk.wait_for_service(timeout_sec=5.0):
            raise RuntimeError("FK service unavailable")
        future = fk.call_async(GetRobotPose.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=12.0)
        if not future.done() or future.result() is None:
            raise RuntimeError("FK request failed")
        p = future.result().pose
        print(f"{label} FK: x={p.position.x:.6f} y={p.position.y:.6f} z={p.position.z:.6f}", flush=True)

    try:
        collect()
        before = {sid: states.get(sid) for sid in (6, 5, 4, 3, 2, 1)}
        print("before feedback:", before, flush=True)
        mismatch = {sid: (states.get(sid), value) for sid, value in expected.items()
                    if states.get(sid) is None or abs(states[sid] - value) > tolerance}
        if mismatch:
            raise RuntimeError(f"start-state mismatch: {mismatch}")
        pose("before")
        deadline = time.monotonic() + 10.0
        while publisher.get_subscription_count() < 1 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if publisher.get_subscription_count() < 1:
            raise RuntimeError("/servo_controller has no subscriber")
        message = ServosPosition()
        message.duration = duration
        message.position_unit = "pulse"
        for sid in command_ids:
            item = ServoPosition()
            item.id = sid
            item.position = float(target[sid])
            message.position.append(item)
        publisher.publish(message)
        print(f"sent exactly one stage: {spec['stage']}; IDs={command_ids}", flush=True)
        end = time.monotonic() + duration + 1.5
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.2)
        after = {sid: states.get(sid) for sid in (6, 5, 4, 3, 2, 1)}
        print("after feedback:", after, flush=True)
        mismatch = {sid: (states.get(sid), value) for sid, value in target.items()
                    if states.get(sid) is None or abs(states[sid] - value) > tolerance}
        if mismatch:
            raise RuntimeError(f"target feedback mismatch: {mismatch}")
        pose("after")
        print(f"stage {spec['stage']} complete; stop for physical inspection.", flush=True)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--plan", type=Path)
    ap.add_argument("--stage", choices=(
        "transfer", "near", "grasp", "close", "lift",
        "place", "open", "retreat", "home",
    ))
    ap.add_argument("--execute", action="store_true")
    ap.add_argument("--accept-known-height-fallback", action="store_true",
                    help="confirm target is the calibrated 28mm red block")
    ap.add_argument("--supervised-near-base", action="store_true",
                    help="use strict-IK pitch66 diagnostic candidate; one stage at a time")
    ap.add_argument("--supervised-experimental-pitch66", action="store_true",
                    help="use experimental pitch66 candidate outside trial13 scope; one stage at a time")
    ap.add_argument("--supervised-experimental-unknown-height", action="store_true",
                    help="use measured unknown-height pitch66 candidate; one stage at a time")
    ap.add_argument("--confirm-current-reference-orientation", action="store_true",
                    help="confirm current block direction matches the successful trial13 grasp")
    ap.add_argument("--close-pulse", type=int, default=DEFAULT_CLOSE)
    ap.add_argument("--feedback-tolerance", type=int, default=8)
    ap.add_argument("--duration", type=float, default=8.0)
    ap.add_argument("--inner-spec")
    args = ap.parse_args()

    if args.inner_spec:
        return run_inner(json.loads(base64.b64decode(args.inner_spec).decode("utf-8")))
    if args.plan is None or args.stage is None:
        ap.error("--plan and --stage required")
    if not 0 <= args.close_pulse <= 1000:
        ap.error("--close-pulse must be in 0..1000")
    report = json.loads(args.plan.read_text(encoding="utf-8"))
    supervised_pitch66 = (args.supervised_near_base
                         or args.supervised_experimental_pitch66
                         or args.supervised_experimental_unknown_height)
    if args.execute and args.stage == "transfer" and supervised_pitch66:
        input_path = Path(report.get("perception", {}).get("input_report", ""))
        if not input_path.is_file():
            reject("supervised transfer requires source home perception report")
        source = json.loads(input_path.read_text(encoding="utf-8"))
        samples = source.get("samples", [])
        # Standard sampler stores rgb_stamp; unconstrained diagnostic stores
        # common synchronized stamp as stamp.
        stamps = [row.get("rgb_stamp", row.get("stamp")) for row in samples]
        if (not stamps or any(not isinstance(stamp, list) or len(stamp) != 2
                              for stamp in stamps)):
            reject("supervised transfer requires stamped RGB samples")
        latest = max(sec + ns * 1e-9 for sec, ns in stamps)
        age = time.time() - latest
        if not 0 <= age <= 900:
            reject(f"supervised transfer requires fresh home sample (age={age:.1f}s)")
    best = validate_plan(
        report, args.accept_known_height_fallback, args.supervised_near_base,
        args.supervised_experimental_pitch66,
        args.supervised_experimental_unknown_height,
        args.confirm_current_reference_orientation,
    )
    spec = make_spec(best, args.stage, args.close_pulse,
                     args.feedback_tolerance, args.duration)
    preflight = {
        "schema": "perception-grasp-single-stage-v1",
        "source_plan": str(args.plan),
        "pitch_deg": best["pitch_deg"],
        "id2_pulse": best["id2_pulse"],
        "grasp_height_strategy": best.get("grasp_height_strategy"),
        "supervised_near_base": args.supervised_near_base,
        "supervised_experimental_pitch66": args.supervised_experimental_pitch66,
        "supervised_experimental_unknown_height": args.supervised_experimental_unknown_height,
        "current_orientation_confirmed": args.confirm_current_reference_orientation,
        "automatic_execution_allowed": best["automatic_execution_allowed"],
        **spec,
        "height_validation": report.get("perception", {}).get("height_validation"),
        "known_height_fallback_explicitly_accepted": args.accept_known_height_fallback,
        "motion_requested": args.execute,
        "height_evidence_warning": (
            "known 28mm object height only; registered top depth unavailable"
            if (args.accept_known_height_fallback
                and report.get("perception", {}).get("height_validation", {}).get(
                    "mode") == "known_object_height_only") else None
        ),
        "servo_command_sent": False,
    }
    print(json.dumps(preflight, ensure_ascii=False, indent=2))
    if not args.execute:
        print("PREFLIGHT ONLY: no servo command sent.", file=sys.stderr)
        return 0

    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
    script_payload = base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    spec_payload = base64.b64encode(json.dumps(spec).encode("utf-8")).decode("ascii")
    remote_file = "/tmp/execute_perceived_grasp_stage.py"
    inner = "\n".join([
        "export ROS_DOMAIN_ID=100",
        "source /opt/ros/humble/setup.zsh",
        "source /home/ubuntu/ros2_ws/install/setup.zsh",
        f"printf %s {shlex.quote(script_payload)} | base64 -d > {remote_file}",
        f"python3 {remote_file} --inner-spec {shlex.quote(spec_payload)}",
    ])
    remote = "docker exec -i -u ubuntu ArmPiUltra /bin/zsh -lc " + shlex.quote(inner)
    env = os.environ.copy()
    env["SSHPASS"] = ARM_SSH_PASSWORD
    command = [
        "sshpass", "-e", "ssh", "-T", "-o", "StrictHostKeyChecking=no",
        "-o", "ConnectTimeout=10", ROBOT_SSH_TARGET, remote,
    ]
    try:
        result = subprocess.run(command, env=env, check=False, timeout=90)
    except subprocess.TimeoutExpired:
        print("stage timeout after 90s; query arm state before retry", file=sys.stderr)
        return 124
    return result.returncode


if __name__ == "__main__":
    raise SystemExit(main())
