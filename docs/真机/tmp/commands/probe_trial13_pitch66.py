#!/usr/bin/env python3
"""Supervised trial-13 pitch-66 observation only: home <-> z=80mm.

No descent to contact height or gripper closure. Default is read-only. Each
--execute invocation sends exactly one stage after servo start-state checks.
"""
from __future__ import annotations

import argparse
import base64
import hashlib
import json
import math
import os
import shlex
import subprocess
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
from execute_perceived_grasp_staged import HOME, OPEN
from plan_grid_grasp import id2_from_yaw, remote_ik, solve_nominal_fk_xy, tcp_correction

PITCH = 66.0
OBSERVE_Z = 0.080
REFERENCE = np.array([0.12401123243383694, -0.0029925400888280197])
MAX_REFERENCE_DELTA_M = 0.005
MIN_JOINT_MARGIN = 100
DEFAULT_BASE = HERE.parent / "data" / "grasp_trial_13_pitch66_fresh_base.json"
DEFAULT_REPORT = HERE.parent / "data" / "trial13_pitch66_observation.json"


def reject(reason: str):
    raise SystemExit(f"reject: {reason}")


def verify_source(base_path: Path):
    base = json.loads(base_path.read_text(encoding="utf-8"))
    pose = json.loads(Path(base["input_report"]).read_text(encoding="utf-8"))
    if (not base.get("frame_verified") or base.get("unverified")
            or not base.get("endpoint_captured_with_stable_home")
            or base.get("endpoint_source") != "input_report.arm_state captured FK"
            or not base.get("plane_correction", {}).get("validation_accepted")
            or not pose.get("arm_state", {}).get("stable_at_required_home")
            or pose.get("height_validation", {}).get("mode") != "registered_top_depth"
            or not pose.get("quality", {}).get("accepted")
            or pose.get("valid_frames", 0) < 10):
        reject("home, frame, depth, or correction evidence missing")
    center = np.asarray(base["center_base_corrected_m"][:2], dtype=float)
    if not np.all(np.isfinite(center)):
        reject("nonfinite target center")
    displacement = float(np.linalg.norm(center - REFERENCE))
    if displacement > MAX_REFERENCE_DELTA_M:
        reject(f"block moved {displacement * 1000:.1f}mm from trial 13")
    return center, displacement


def make_report(base_path: Path):
    center, displacement = verify_source(base_path)
    nominal, yaw = solve_nominal_fk_xy(center, PITCH)
    id2 = int(round(id2_from_yaw(yaw, 0)))
    xy = nominal + tcp_correction(id2)[0]
    ik = remote_ik([float(xy[0]), float(xy[1]), OBSERVE_Z], PITCH)
    if not ik["strict_ok"]:
        reject(f"observation IK failed: {ik['error_tail']}")
    pulses = ik["raw_pulse_id6_to_id2"][:4] + [id2]
    margin = min(min(p, 1000 - p) for p in pulses)
    if margin < MIN_JOINT_MARGIN:
        reject(f"observation joint margin {margin} < {MIN_JOINT_MARGIN}")
    return {
        "schema": "trial13-pitch66-observation-v1",
        "source_base": str(base_path.resolve()),
        "source_base_sha256": hashlib.sha256(base_path.read_bytes()).hexdigest(),
        "center_base_xy_m": center.tolist(),
        "reference_displacement_mm": displacement * 1000,
        "pitch_deg": PITCH,
        "id2_pulse": id2,
        "observe_fk_m": [float(xy[0]), float(xy[1]), OBSERVE_Z],
        "observe_pulses_id6_to_id2": pulses,
        "joint_margin_pulse": margin,
        "height_calibrated_for_grasp": False,
        "collision_clearance_verified": False,
        "servo_command_sent": False,
    }


def stage_spec(report: dict, stage: str):
    observe = dict(zip((6, 5, 4, 3, 2), report["observe_pulses_id6_to_id2"]))
    if stage == "observe":
        expected, target = {**HOME, 1: OPEN}, {**observe, 1: OPEN}
    else:
        expected, target = {**observe, 1: OPEN}, {**HOME, 1: OPEN}
    return {
        "stage": f"trial13_{stage}",
        "expected": {str(k): v for k, v in expected.items()},
        "target": {str(k): v for k, v in target.items()},
        "command_ids": [6, 5, 4, 3, 2],
        "tolerance": 8,
        "duration": 8.0,
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--base-report", type=Path, default=DEFAULT_BASE)
    ap.add_argument("--report", type=Path, default=DEFAULT_REPORT)
    ap.add_argument("--stage", choices=("observe", "home"), default="observe")
    ap.add_argument("--execute", action="store_true")
    args = ap.parse_args()
    if args.stage == "observe" and not args.execute:
        report = make_report(args.base_report)
        args.report.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    else:
        if not args.report.exists():
            reject("run observation preflight first")
        report = json.loads(args.report.read_text(encoding="utf-8"))
        if report.get("schema") != "trial13-pitch66-observation-v1":
            reject("invalid observation report")
        source = Path(report["source_base"])
        if (not source.exists() or
                hashlib.sha256(source.read_bytes()).hexdigest() != report["source_base_sha256"]):
            reject("source base report changed")
        if args.stage == "observe":
            fresh = make_report(source)
            if fresh["observe_pulses_id6_to_id2"] != report["observe_pulses_id6_to_id2"]:
                reject("observation IK changed; repeat preflight")
    spec = stage_spec(report, args.stage)
    print(json.dumps({"report": str(args.report), "spec": spec,
                      "height_calibrated_for_grasp": False,
                      "motion_requested": args.execute}, indent=2), flush=True)
    if not args.execute:
        return 0
    # Reuse existing one-stage feedback-checked publisher inside robot container.
    executor = HERE / "execute_perceived_grasp_staged.py"
    script_payload = base64.b64encode(executor.read_bytes()).decode("ascii")
    spec_payload = base64.b64encode(json.dumps(spec).encode("utf-8")).decode("ascii")
    inner = "\n".join([
        "export ROS_DOMAIN_ID=100",
        "source /opt/ros/humble/setup.zsh",
        "source /home/ubuntu/ros2_ws/install/setup.zsh",
        f"printf %s {shlex.quote(script_payload)} | base64 -d > /tmp/execute_perceived_grasp_stage.py",
        f"python3 /tmp/execute_perceived_grasp_stage.py --inner-spec {shlex.quote(spec_payload)}",
    ])
    remote = "docker exec -i -u ubuntu ArmPiUltra /bin/zsh -lc " + shlex.quote(inner)
    env = os.environ.copy()
    env["SSHPASS"] = ARM_SSH_PASSWORD
    cmd = ["sshpass", "-e", "ssh", "-T", "-o", "StrictHostKeyChecking=no",
           "-o", "ConnectTimeout=10", ROBOT_SSH_TARGET, remote]
    try:
        return subprocess.run(cmd, env=env, check=False, timeout=90).returncode
    except subprocess.TimeoutExpired:
        print("remote stage timed out; inspect arm state before retry", file=sys.stderr)
        return 124


if __name__ == "__main__":
    raise SystemExit(main())
