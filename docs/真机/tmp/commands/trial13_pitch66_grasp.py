#!/usr/bin/env python3
"""Supervised trial-13 pitch-66 grasp stages; one feedback-checked command at a time.

Requires matching trial13 observation report. Does not run unattended; physical
clearance and block position must be checked before close and lift.
"""
from __future__ import annotations

import argparse
import base64
import hashlib
import json
import os
import shlex
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
from execute_perceived_grasp_staged import HOME, OPEN

REPORT = HERE.parent / "data" / "trial13_pitch66_observation.json"
# Strict fixed-pitch IK, same XY as observation. ID2 is held at 530.
POSES = {
    "observe": [473, 482, 757, 125, 530],  # FK z=80 mm
    "near40": [473, 502, 877, 224, 530],   # FK z=40 mm
    "grasp20": [473, 497, 920, 272, 530],  # FK z=20 mm
}
CLOSE = 550
ARM_IDS = (6, 5, 4, 3, 2)


def reject(reason: str):
    raise SystemExit(f"reject: {reason}")


def check_report():
    if not REPORT.exists():
        reject("trial13 observation report missing")
    report = json.loads(REPORT.read_text(encoding="utf-8"))
    source = Path(report["source_base"])
    if (report.get("schema") != "trial13-pitch66-observation-v1"
            or report.get("pitch_deg") != 66.0
            or report.get("observe_pulses_id6_to_id2") != POSES["observe"]
            or not source.exists()
            or hashlib.sha256(source.read_bytes()).hexdigest() != report["source_base_sha256"]):
        reject("trial13 observation evidence changed")
    return report


def arm(values):
    return dict(zip(ARM_IDS, values))


def stage_spec(stage):
    observe, near, grasp = (arm(POSES[name]) for name in ("observe", "near40", "grasp20"))
    if stage == "near40":
        expected, target, command_ids = {**observe, 1: OPEN}, {**near, 1: OPEN}, list(ARM_IDS)
    elif stage == "grasp20":
        expected, target, command_ids = {**near, 1: OPEN}, {**grasp, 1: OPEN}, list(ARM_IDS)
    elif stage == "close":
        expected, target, command_ids = {**grasp, 1: OPEN}, {**grasp, 1: CLOSE}, [1]
    elif stage == "lift40":
        expected, target, command_ids = {**grasp, 1: CLOSE}, {**near, 1: CLOSE}, list(ARM_IDS)
    elif stage == "place20":
        expected, target, command_ids = {**near, 1: CLOSE}, {**grasp, 1: CLOSE}, list(ARM_IDS)
    elif stage == "open":
        expected, target, command_ids = {**grasp, 1: CLOSE}, {**grasp, 1: OPEN}, [1]
    elif stage == "retreat80":
        expected, target, command_ids = {**grasp, 1: OPEN}, {**observe, 1: OPEN}, list(ARM_IDS)
    elif stage == "home":
        expected, target, command_ids = {**observe, 1: OPEN}, {**HOME, 1: OPEN}, list(ARM_IDS)
    else:
        reject(f"unknown stage: {stage}")
    return {
        "stage": f"trial13_{stage}",
        "expected": {str(k): v for k, v in expected.items()},
        "target": {str(k): v for k, v in target.items()},
        "command_ids": command_ids,
        "tolerance": 8,
        "duration": 2.0 if stage in ("close", "open") else 7.0,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stage", required=True, choices=(
        "near40", "grasp20", "close", "lift40", "place20", "open", "retreat80", "home"))
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args()
    check_report()
    spec = stage_spec(args.stage)
    print(json.dumps({"spec": spec, "motion_requested": args.execute}, indent=2), flush=True)
    if not args.execute:
        return 0
    script = HERE / "execute_perceived_grasp_staged.py"
    payload = base64.b64encode(script.read_bytes()).decode("ascii")
    spec_payload = base64.b64encode(json.dumps(spec).encode("utf-8")).decode("ascii")
    remote_commands = "\n".join([
        "export ROS_DOMAIN_ID=100",
        "source /opt/ros/humble/setup.zsh",
        "source /home/ubuntu/ros2_ws/install/setup.zsh",
        f"printf %s {shlex.quote(payload)} | base64 -d > /tmp/execute_perceived_grasp_stage.py",
        f"python3 /tmp/execute_perceived_grasp_stage.py --inner-spec {shlex.quote(spec_payload)}",
    ])
    remote = "docker exec -i -u ubuntu ArmPiUltra /bin/zsh -lc " + shlex.quote(remote_commands)
    env = os.environ.copy()
    env["SSHPASS"] = ARM_SSH_PASSWORD
    command = ["sshpass", "-e", "ssh", "-T", "-o", "StrictHostKeyChecking=no",
               "-o", "ConnectTimeout=10", ROBOT_SSH_TARGET, remote]
    try:
        return subprocess.run(command, env=env, check=False, timeout=90).returncode
    except subprocess.TimeoutExpired:
        print("stage timed out; inspect robot state before retry", file=sys.stderr)
        return 124


if __name__ == "__main__":
    raise SystemExit(main())
