#!/usr/bin/env python3
"""Development-machine entry point and container-side read-only IK scan."""

import base64 as _base64
import os as _os
import subprocess as _subprocess
import sys as _sys
from pathlib import Path as _Path

if _os.environ.get("SCAN_ARM_PITCH_INNER") != "1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET

    _source = _Path(__file__).read_bytes()
    _payload = _base64.b64encode(_source).decode("ascii")
    _remote_script = "/tmp/scan_arm_pitch_candidates.py"
    _remote_csv = "/tmp/scan_arm_pitch_candidates.csv"
    _local_dir = _Path(__file__).resolve().parent
    _local_log = _local_dir / "scan_arm_pitch_candidates.log"
    _local_csv = _local_dir / "scan_arm_pitch_candidates.csv"
    _remote = (
        "docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
        "'export ROS_DOMAIN_ID=100; export need_compile=False; "
        "export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
        "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
        f"printf %s {_payload} | base64 -d > {_remote_script}; "
        f"SCAN_ARM_PITCH_INNER=1 python3 {_remote_script} {_remote_csv}; "
        "rc=$?; printf __CSV_BEGIN__; if [ -f " + _remote_csv + " ]; then base64 " + _remote_csv + "; fi; "
        "printf __CSV_END__; exit $rc'"
    )
    _env = _os.environ.copy()
    _env["SSHPASS"] = ARM_SSH_PASSWORD
    _cmd = ["sshpass", "-e", "ssh", "-o", "StrictHostKeyChecking=no", "-o", "ConnectTimeout=10", ROBOT_SSH_TARGET, _remote]
    _lines = []
    with _subprocess.Popen(_cmd, env=_env, stdout=_subprocess.PIPE, stderr=_subprocess.STDOUT, text=True, bufsize=1) as _proc:
        assert _proc.stdout is not None
        for _line in _proc.stdout:
            print(_line, end="", flush=True)
            _lines.append(_line)
        _rc = _proc.wait()
    _text = "".join(_lines)
    _local_log.write_text(_text, encoding="utf-8")
    _a = _text.find("__CSV_BEGIN__") + len("__CSV_BEGIN__")
    _b = _text.find("__CSV_END__", _a)
    if _a >= len("__CSV_BEGIN__") and _b >= _a:
        try:
            _local_csv.write_bytes(_base64.b64decode("".join(_text[_a:_b].split())))
            print(f"CSV 已保存：{_local_csv}")
        except Exception as _exc:  # noqa: BLE001
            print(f"CSV 解码失败：{_exc}", file=_sys.stderr)
    print(f"日志已保存：{_local_log}")
    _sys.exit(_rc)

# ======================== container-side scan ========================

import csv
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from kinematics_msgs.srv import SetRobotPose

sys.path.insert(0, "/home/ubuntu/gpd/aurora930_ros2_pcd_bridge")
from gpd_pose_to_arm import (  # noqa: E402
    decompose_to_arm,
    grasp_to_matrix,
    load_grasps,
    load_matrix_yaml,
    quat_to_matrix,
)

CSV_PATH = "/home/ubuntu/gpd/gpd_screenshots/grasps.csv"
CAMERA_INFO = "/home/ubuntu/ros2_ws/src/peripherals/config/camera_info.yaml"
PITCHES = (45.0, 50.0, 54.0, 57.0)
ENDPOINT = quat_to_matrix(
    0.13112335668766778, 0.0, 0.10164082547783326,
    0.8763066800438637, 0.0, 0.48175367410171527, 0.0,
)


def main():
    out = Path(sys.argv[1] if len(sys.argv) > 1 else "/tmp/scan_arm_pitch_candidates.csv")
    grasps = load_grasps(CSV_PATH)
    hand2cam = load_matrix_yaml(CAMERA_INFO, key="hand2cam_tf_matrix")
    rows = []
    rclpy.init()
    node = rclpy.create_node("scan_arm_pitch_candidates_read_only")
    client = node.create_client(SetRobotPose, "/kinematics/set_pose_target")
    try:
        print("READ-ONLY candidate/pitch IK scan")
        print("No /servo_controller messages will be published.")
        print(f"candidates={len(grasps)} pitches={PITCHES}")
        for i, grasp in enumerate(grasps):
            converted = decompose_to_arm(ENDPOINT @ hand2cam @ grasp_to_matrix(grasp))
            pos = converted["position"]
            gpd_pitch = float(converted["pitch_deg"])
            yaw = float(converted["yaw_deg"])
            roll = float(converted["roll_lost_deg"])
            width_mm = float(grasp["grasp_width"]) * 1000.0
            print(f"========== candidate={i} pos=({pos[0]:.4f},{pos[1]:.4f},{pos[2]:.4f}) "
                  f"gpd_pitch={gpd_pitch:.1f} yaw={yaw:.1f} width={width_mm:.1f} "
                  f"roll_lost={roll:.1f} ==========")
            for requested in PITCHES:
                row = {
                    "index": i, "x": float(pos[0]), "y": float(pos[1]), "z": float(pos[2]),
                    "gpd_pitch": gpd_pitch, "requested_pitch": requested,
                    "yaw": yaw, "width_mm": width_mm, "roll_lost": roll,
                    "status": "", "actual_pitch": "", "pulse": "", "error": "",
                }
                if not client.wait_for_service(timeout_sec=5.0):
                    row["status"] = "SERVICE_TIMEOUT"
                    row["error"] = "service unavailable"
                else:
                    req = SetRobotPose.Request()
                    req.position = [float(v) for v in pos]
                    req.pitch = requested
                    req.pitch_range = [requested, requested]
                    req.resolution = 0.5
                    req.duration = 2.0
                    future = client.call_async(req)
                    rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
                    if not future.done():
                        row["status"] = "RESPONSE_TIMEOUT"
                        row["error"] = "response timeout"
                        future.cancel()
                    else:
                        try:
                            response = future.result()
                            pulse = list(response.pulse)
                            rpy = list(response.rpy)
                            row["status"] = "IK" if len(pulse) == 5 else "NO_IK"
                            row["actual_pitch"] = rpy[1] if len(rpy) >= 2 else ""
                            row["pulse"] = "[" + ",".join(str(int(v)) for v in pulse) + "]"
                            print(f"candidate={i} requested={requested:.1f} => {row['status']} "
                                  f"actual_pitch={row['actual_pitch']} pulse={row['pulse']}", flush=True)
                        except Exception as exc:  # noqa: BLE001
                            row["status"] = "SERVICE_ERROR"
                            row["error"] = str(exc)
                if row["status"] != "IK":
                    print(f"candidate={i} requested={requested:.1f} => {row['status']} {row['error']}", flush=True)
                rows.append(row)
                time.sleep(0.2)
        out.parent.mkdir(parents=True, exist_ok=True)
        fields = list(rows[0]) if rows else []
        with out.open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=fields)
            writer.writeheader()
            writer.writerows(rows)
        print(f"Wrote {len(rows)} rows to {out}")
        print("Safety: no servo command was sent.")
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
