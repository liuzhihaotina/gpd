#!/usr/bin/env python3
"""开发机入口：扫描候选抓取点的安全高度与 ArmPi pitch 可达性。

只调用 /kinematics/set_pose_target；绝不发布 /servo_controller。
测试：候选 0~4、z 上移 0/20/40/60mm、pitch 45/50/54/57°。
注意：z 上移只是 IK 可达性诊断，不是建议真机目标。
"""

import base64
import os
import subprocess
import sys
from pathlib import Path

if os.environ.get("SAFE_TARGET_SCAN_INNER") != "1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET

    source = Path(__file__).read_bytes()
    payload = base64.b64encode(source).decode("ascii")
    remote_script = "/tmp/scan_candidate_safe_targets.py"
    remote_csv = "/tmp/scan_candidate_safe_targets.csv"
    local_dir = Path(__file__).resolve().parent
    local_log = local_dir / "scan_candidate_safe_targets.log"
    local_csv = local_dir / "scan_candidate_safe_targets.csv"
    remote = (
        "docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
        "'export ROS_DOMAIN_ID=100; export need_compile=False; "
        "export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
        "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
        f"printf %s {payload} | base64 -d > {remote_script}; "
        f"SAFE_TARGET_SCAN_INNER=1 python3 {remote_script} {remote_csv}; "
        "rc=$?; printf __CSV_BEGIN__; if [ -f " + remote_csv + " ]; then base64 " + remote_csv + "; fi; "
        "printf __CSV_END__; exit $rc'"
    )
    env = os.environ.copy()
    env["SSHPASS"] = ARM_SSH_PASSWORD
    cmd = [
        "sshpass", "-e", "ssh", "-o", "StrictHostKeyChecking=no",
        "-o", "ConnectTimeout=10", ROBOT_SSH_TARGET, remote,
    ]
    lines = []
    with subprocess.Popen(cmd, env=env, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, text=True, bufsize=1) as proc:
        assert proc.stdout is not None
        for line in proc.stdout:
            print(line, end="", flush=True)
            lines.append(line)
        rc = proc.wait()
    text = "".join(lines)
    local_log.write_text(text, encoding="utf-8")
    begin = text.find("__CSV_BEGIN__") + len("__CSV_BEGIN__")
    end = text.find("__CSV_END__", begin)
    if begin >= len("__CSV_BEGIN__") and end >= begin:
        try:
            local_csv.write_bytes(base64.b64decode("".join(text[begin:end].split())))
            print(f"CSV 已保存：{local_csv}")
        except Exception as exc:  # noqa: BLE001
            print(f"CSV 解码失败：{exc}", file=sys.stderr)
    print(f"日志已保存：{local_log}")
    raise SystemExit(rc)

# ======================== container-side read-only scan ========================
import csv
import sys
import time
from pathlib import Path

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
Z_LIFTS = (0.000, 0.020, 0.040, 0.060)
PITCHES = (45.0, 50.0, 54.0, 57.0)
ENDPOINT = quat_to_matrix(
    0.13112335668766778, 0.0, 0.10164082547783326,
    0.8763066800438637, 0.0, 0.48175367410171527, 0.0,
)


def main():
    out = Path(sys.argv[1] if len(sys.argv) > 1 else "/tmp/scan_candidate_safe_targets.csv")
    grasps = load_grasps(CSV_PATH)
    hand2cam = load_matrix_yaml(CAMERA_INFO, key="hand2cam_tf_matrix")
    rows = []
    rclpy.init()
    node = rclpy.create_node("scan_candidate_safe_targets_read_only")
    client = node.create_client(SetRobotPose, "/kinematics/set_pose_target")
    total = len(grasps) * len(Z_LIFTS) * len(PITCHES)
    count = 0
    try:
        print("READ-ONLY safe-target IK scan", flush=True)
        print("No /servo_controller messages will be published.", flush=True)
        print(f"candidates={len(grasps)} z_lifts_mm={[int(v*1000) for v in Z_LIFTS]} pitches={PITCHES}", flush=True)
        for index, grasp in enumerate(grasps):
            converted = decompose_to_arm(ENDPOINT @ hand2cam @ grasp_to_matrix(grasp))
            base = converted["position"]
            gpd_pitch = float(converted["pitch_deg"])
            yaw = float(converted["yaw_deg"])
            roll = float(converted["roll_lost_deg"])
            width_mm = float(grasp["grasp_width"]) * 1000.0
            print(f"========== candidate={index} base=({base[0]:.4f},{base[1]:.4f},{base[2]:.4f}) "
                  f"width={width_mm:.1f} yaw={yaw:.1f} roll_lost={roll:.1f} ==========")
            for lift in Z_LIFTS:
                x, y, z = float(base[0]), float(base[1]), float(base[2] + lift)
                for pitch in PITCHES:
                    count += 1
                    row = {
                        "index": index, "z_lift_m": lift, "x": x, "y": y, "z": z,
                        "gpd_pitch": gpd_pitch, "requested_pitch": pitch,
                        "yaw": yaw, "width_mm": width_mm, "roll_lost": roll,
                        "status": "", "actual_pitch": "", "pulse": "", "error": "",
                    }
                    if not client.wait_for_service(timeout_sec=5.0):
                        row["status"] = "SERVICE_TIMEOUT"
                        row["error"] = "service unavailable"
                    else:
                        req = SetRobotPose.Request()
                        req.position = [x, y, z]
                        req.pitch = pitch
                        req.pitch_range = [pitch, pitch]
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
                            except Exception as exc:  # noqa: BLE001
                                row["status"] = "SERVICE_ERROR"
                                row["error"] = str(exc)
                    rows.append(row)
                    if row["status"] == "IK":
                        print(f"[{count}/{total}] candidate={index} lift={lift*1000:.0f}mm "
                              f"pitch={pitch:.0f} => IK actual={row['actual_pitch']} "
                              f"pulse={row['pulse']}", flush=True)
                    else:
                        print(f"[{count}/{total}] candidate={index} lift={lift*1000:.0f}mm "
                              f"pitch={pitch:.0f} => {row['status']} {row['error']}", flush=True)
                    time.sleep(0.15)
        out.parent.mkdir(parents=True, exist_ok=True)
        fields = list(rows[0]) if rows else []
        with out.open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=fields)
            writer.writeheader()
            writer.writerows(rows)
        print(f"Wrote {len(rows)}/{total} rows to {out}", flush=True)
        print("Safety: no servo command was sent.", flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
