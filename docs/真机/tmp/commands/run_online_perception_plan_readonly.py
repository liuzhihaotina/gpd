#!/usr/bin/env python3
"""Run online perception -> base correction -> strict planning, read-only.

Remote sampler subscribes sensors/servo feedback and calls current FK only.
Local stages convert, plan through strict IK service, and optionally emit a
non-executable high-stage review. No motion publisher exists in this program.
"""
from __future__ import annotations

import argparse
import base64
import json
import os
import re
import shlex
import subprocess
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET

DEFAULT_DATA = HERE.parent / "data"
DEFAULT_CAMERA_INFO = HERE.parents[1] / "received" / "camera_info.yaml"
DEFAULT_CORRECTION = DEFAULT_DATA / "perception_plane_correction_v1.json"
SAMPLER = HERE / "sample_online_red_object_pose.py"
CONVERTER = HERE / "perception_to_base.py"
PLANNER = HERE / "plan_perceived_grasp.py"
PREPARE = HERE / "prepare_perception_high_stage.py"


def run(command: list[str], *, timeout: float, env=None):
    return subprocess.run(
        command, capture_output=True, text=True, check=False,
        timeout=timeout, env=env,
    )


def run_live_stderr(command: list[str], *, timeout: float):
    """Capture stdout while relaying stderr progress immediately."""
    process = subprocess.Popen(
        command, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
        text=True, bufsize=1,
    )
    stdout_lines: list[str] = []
    stderr_lines: list[str] = []

    def collect_stdout():
        assert process.stdout is not None
        stdout_lines.extend(process.stdout)

    def relay_stderr():
        assert process.stderr is not None
        for line in process.stderr:
            stderr_lines.append(line)
            print(line, file=sys.stderr, end="", flush=True)

    stdout_thread = threading.Thread(target=collect_stdout, daemon=True)
    stderr_thread = threading.Thread(target=relay_stderr, daemon=True)
    stdout_thread.start()
    stderr_thread.start()
    try:
        returncode = process.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        process.kill()
        returncode = 124
        process.wait()
        stderr_lines.append(f"planning timeout after {timeout:.0f}s\n")
        print(stderr_lines[-1], file=sys.stderr, end="", flush=True)
    stdout_thread.join(timeout=2.0)
    stderr_thread.join(timeout=2.0)
    return subprocess.CompletedProcess(
        command, returncode, "".join(stdout_lines), "".join(stderr_lines)
    )


def ssh_command(remote: str) -> list[str]:
    return [
        "sshpass", "-e", "ssh", "-T", "-o", "StrictHostKeyChecking=no",
        "-o", "ConnectTimeout=10", ROBOT_SSH_TARGET, remote,
    ]


def save_process_log(path: Path, result: subprocess.CompletedProcess):
    path.write_text(
        result.stdout + ("\nSTDERR\n" + result.stderr if result.stderr else ""),
        encoding="utf-8",
    )


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--name", default=time.strftime("online_%Y%m%d_%H%M%S"))
    ap.add_argument("--output-dir", type=Path, default=DEFAULT_DATA)
    ap.add_argument("--frames", type=int, default=10)
    ap.add_argument("--timeout", type=float, default=90.0)
    ap.add_argument("--camera-info", type=Path, default=DEFAULT_CAMERA_INFO)
    ap.add_argument("--plane-correction", type=Path, default=DEFAULT_CORRECTION)
    ap.add_argument("--reference-orientation-confirmed", action="store_true",
                    help="operator/fixture confirms calibrated block orientation")
    ap.add_argument("--cube-edge-selection", type=Path,
                    help="read-only two-edge minimum-rotation proposal; review only")
    ap.add_argument("--cube-edge-base-deg", type=float,
                    help="selected cube XY edge angle in robot base frame")
    ap.add_argument("--validated-id2-pulse", type=int,
                    help="physically validated ID2 pulse for selected edge")
    ap.add_argument("--gripper-parallel-edge", action="store_true",
                    help="physical confirmation: gripper direction parallel selected edge")
    ap.add_argument("--allow-known-height-fallback", action="store_true",
                    help="for this known 28mm red block: allow RGB+table center "
                         "when registered top depth is absent")
    ap.add_argument("--force", action="store_true")
    args = ap.parse_args()

    if not re.fullmatch(r"[A-Za-z0-9_.-]+", args.name):
        ap.error("--name may contain only A-Z, a-z, 0-9, dot, underscore, dash")
    if not args.reference_orientation_confirmed:
        ap.error("--reference-orientation-confirmed is required; yaw is not automated")
    direction_arguments = []
    if args.cube_edge_selection:
        if args.gripper_parallel_edge or args.cube_edge_base_deg is not None or args.validated_id2_pulse is not None:
            ap.error("selection proposal conflicts with manual direction flags")
        from select_cube_edge_min_rotation import validate_proposal
        validate_proposal(json.loads(args.cube_edge_selection.read_text(encoding="utf-8")))
        direction_arguments = ["--cube-edge-selection", str(args.cube_edge_selection)]
    else:
        if not args.gripper_parallel_edge or args.cube_edge_base_deg is None or args.validated_id2_pulse is None:
            ap.error("provide a two-edge proposal or complete manual direction flags")
        if not 0 <= args.validated_id2_pulse <= 1000:
            ap.error("--validated-id2-pulse must be in 0..1000")
        direction_arguments = ["--cube-edge-base-deg", str(args.cube_edge_base_deg),
                               "--validated-id2-pulse", str(args.validated_id2_pulse),
                               "--gripper-parallel-edge"]
    if not 5 <= args.frames <= 30:
        ap.error("--frames must be in 5..30")

    args.output_dir.mkdir(parents=True, exist_ok=True)
    paths = {
        "pose": args.output_dir / f"{args.name}_pose.json",
        "base": args.output_dir / f"{args.name}_base.json",
        "plan": args.output_dir / f"{args.name}_plan.json",
        "high_review": args.output_dir / f"{args.name}_high_review.json",
        "sample_log": args.output_dir / f"{args.name}_sample.log",
        "summary": args.output_dir / f"{args.name}_summary.json",
    }
    if not args.force:
        existing = [str(path) for path in paths.values() if path.exists()]
        if existing:
            raise SystemExit("refuse overwrite: " + ", ".join(existing))

    payload = base64.b64encode(SAMPLER.read_bytes()).decode("ascii")
    remote_script = f"/tmp/{args.name}_sample.py"
    remote_report = f"/tmp/{args.name}_pose.json"
    inner = "\n".join([
        "export ROS_DOMAIN_ID=100",
        "source /opt/ros/humble/setup.zsh",
        "source /home/ubuntu/third_party_ros2/third_party_ws/install/setup.zsh",
        "source /home/ubuntu/ros2_ws/install/setup.zsh",
        f"printf %s {shlex.quote(payload)} | base64 -d > {shlex.quote(remote_script)}",
        (
            f"python3 {shlex.quote(remote_script)} --frames {args.frames} "
            f"--timeout {args.timeout:.3f} --max-stamp-gap 0.03 "
            f"--require-home-arm-state --output {shlex.quote(remote_report)}"
            + (" --allow-known-height-fallback"
               if args.allow_known_height_fallback else "")
        ),
    ])
    remote = (
        "docker exec -i -u ubuntu ArmPiUltra /bin/zsh -lc "
        + shlex.quote(inner)
    )
    environment = os.environ.copy()
    environment["SSHPASS"] = ARM_SSH_PASSWORD
    sample = run(
        ssh_command(remote), timeout=args.timeout + 60.0, env=environment
    )
    save_process_log(paths["sample_log"], sample)
    if sample.returncode != 0:
        raise SystemExit(
            f"online sample rejected rc={sample.returncode}; log={paths['sample_log']}"
        )

    fetch = run(
        ssh_command(f"docker exec ArmPiUltra cat {shlex.quote(remote_report)}"),
        timeout=30.0, env=environment,
    )
    if fetch.returncode != 0:
        raise SystemExit(f"cannot fetch container report: {fetch.stderr.strip()}")
    paths["pose"].write_text(fetch.stdout, encoding="utf-8")
    pose = json.loads(fetch.stdout)
    if pose.get("servo_command_sent") is not False:
        raise SystemExit("sample report is not explicitly read-only")
    if pose.get("quality", {}).get("accepted") is not True:
        raise SystemExit("sample quality rejected")
    if pose.get("arm_state", {}).get("stable_at_required_home") is not True:
        raise SystemExit("sample lacks stable-home arm evidence")

    conversion = run([
        sys.executable, str(CONVERTER),
        "--report", str(paths["pose"]),
        "--camera-info", str(args.camera_info),
        "--endpoint-from-report",
        "--plane-correction", str(args.plane_correction),
        "--output", str(paths["base"]),
    ], timeout=60.0)
    if conversion.returncode != 0:
        raise SystemExit("base conversion rejected: " + conversion.stderr.strip())

    print(
        "PLANNING: strict IK checks start; progress follows "
        "(up to 20 checks, each hard-timeout 30s).",
        file=sys.stderr, flush=True,
    )
    planning = run_live_stderr([
        sys.executable, str(PLANNER),
        "--base-report", str(paths["base"]),
        "--reference-orientation-confirmed",
        *direction_arguments,
        "--output", str(paths["plan"]),
    ], timeout=700.0)
    if not paths["plan"].exists():
        raise SystemExit("planner produced no report: " + planning.stderr.strip())

    high_review_created = False
    high_review_rejection = None
    if planning.returncode == 0:
        review = run([
            sys.executable, str(PREPARE),
            "--plan", str(paths["plan"]),
            "--output", str(paths["high_review"]),
        ], timeout=30.0)
        high_review_created = review.returncode == 0
        if not high_review_created:
            high_review_rejection = review.stderr.strip()
    else:
        high_review_rejection = planning.stderr.strip()

    base = json.loads(paths["base"].read_text(encoding="utf-8"))
    plan = json.loads(paths["plan"].read_text(encoding="utf-8"))
    selected = plan.get("plan", {}).get("best")
    feasible = plan.get("plan", {}).get("best_feasible_but_not_necessarily_safe")
    summary = {
        "schema": "online-perception-plan-readonly-summary-v1",
        "name": args.name,
        "artifacts": {key: str(value) for key, value in paths.items()},
        "frames_collected": pose["frames_collected"],
        "valid_frames": pose["valid_frames"],
        "height_validation": pose.get("height_validation"),
        "known_height_fallback_enabled": pose.get("known_height_fallback_enabled", False),
        "arm_stable_at_required_home": True,
        "endpoint_source": base["endpoint_source"],
        "center_base_raw_m": base["center_base_raw_m"],
        "center_base_corrected_m": base["center_base_corrected_m"],
        "planner_returncode": planning.returncode,
        "automatic_plan_available": selected is not None,
        "selected": ({
            "pitch_deg": selected["pitch_deg"],
            "id2_pulse": selected["id2_pulse"],
            "predicted_finger_height_difference_mm": selected[
                "predicted_finger_height_difference_mm"
            ],
        } if selected else None),
        "best_feasible_rejection": ({
            "pitch_deg": feasible["pitch_deg"],
            "id2_pulse": feasible["id2_pulse"],
            "predicted_finger_height_difference_mm": feasible[
                "predicted_finger_height_difference_mm"
            ],
            "reasons": feasible["automatic_safety_reasons"],
        } if feasible and not selected else None),
        "high_review_created": high_review_created,
        "high_review_rejection": high_review_rejection,
        "execution_enabled": False,
        "servo_command_sent": False,
    }
    paths["summary"].write_text(
        json.dumps(summary, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0 if planning.returncode == 0 and high_review_created else 3


if __name__ == "__main__":
    raise SystemExit(main())
