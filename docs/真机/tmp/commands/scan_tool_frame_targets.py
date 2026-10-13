#!/usr/bin/env python3
"""开发机入口：扫描 GPD grasp frame 到 ArmPi target 的工具原点偏移。

只调用 /kinematics/set_pose_target；绝不发布 /servo_controller。
目标模型：target = raw + depth*approach + lateral*binormal + height*axis。
"""

import base64
import os
import subprocess
import sys
from pathlib import Path

if os.environ.get("TOOL_FRAME_SCAN_INNER") != "1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET

    source = Path(__file__).read_bytes()
    payload = base64.b64encode(source).decode("ascii")
    remote_script = "/tmp/scan_tool_frame_targets.py"
    remote_csv = "/tmp/scan_tool_frame_targets.csv"
    local_dir = Path(__file__).resolve().parent
    local_log = local_dir / "scan_tool_frame_targets.log"
    local_csv = local_dir / "scan_tool_frame_targets.csv"
    remote = (
        "docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
        "'export ROS_DOMAIN_ID=100; export need_compile=False; "
        "export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
        "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
        f"printf %s {payload} | base64 -d > {remote_script}; "
        f"TOOL_FRAME_SCAN_INNER=1 python3 {remote_script} {remote_csv}; "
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

import numpy as np
import rclpy
from kinematics_msgs.srv import SetRobotPose

sys.path.insert(0, "/home/ubuntu/gpd/aurora930_ros2_pcd_bridge")
from gpd_pose_to_arm import (  # noqa: E402
    grasp_to_matrix,
    load_grasps,
    load_matrix_yaml,
    quat_to_matrix,
)

CSV_PATH = "/home/ubuntu/gpd/gpd_screenshots/grasps.csv"
CAMERA_INFO = "/home/ubuntu/ros2_ws/src/peripherals/config/camera_info.yaml"
DEPTHS = (0.030, 0.040, 0.050)
LATERALS = (-0.020, 0.000, 0.020)
HEIGHTS = (-0.020, 0.000, 0.020)
PITCHES = (45.0, 50.0, 54.0)
ENDPOINT = quat_to_matrix(
    0.13112335668766778, 0.0, 0.10164082547783326,
    0.8763066800438637, 0.0, 0.48175367410171527, 0.0,
)
FIXED_OFFSET = np.array([0.010, 0.009, -0.069])


def main():
    out = Path(sys.argv[1] if len(sys.argv) > 1 else "/tmp/scan_tool_frame_targets.csv")
    grasps = load_grasps(CSV_PATH)
    hand2cam = load_matrix_yaml(CAMERA_INFO, key="hand2cam_tf_matrix")
    rows = []
    rclpy.init()
    node = rclpy.create_node("scan_tool_frame_targets_read_only")
    client = node.create_client(SetRobotPose, "/kinematics/set_pose_target")
    total = len(grasps) * len(DEPTHS) * len(LATERALS) * len(HEIGHTS) * len(PITCHES)
    count = 0
    try:
        print("READ-ONLY tool-frame target scan", flush=True)
        print("No /servo_controller messages will be published.", flush=True)
        print(f"total requests={total}", flush=True)
        for index, grasp in enumerate(grasps):
            T = ENDPOINT @ hand2cam @ grasp_to_matrix(grasp)
            raw = T[:3, 3]
            R = T[:3, :3]
            approach, binormal, axis = R[:, 0], R[:, 1], R[:, 2]
            coeff = np.array([np.dot(FIXED_OFFSET, approach),
                              np.dot(FIXED_OFFSET, binormal),
                              np.dot(FIXED_OFFSET, axis)])
            print(
                f"candidate={index} raw=({raw[0]:.4f},{raw[1]:.4f},{raw[2]:.4f}) "
                f"fixed_local=(depth={coeff[0]*1000:.1f}, lateral={coeff[1]*1000:.1f}, "
                f"height={coeff[2]*1000:.1f})mm",
                flush=True,
            )
            for depth in DEPTHS:
                for lateral in LATERALS:
                    for height in HEIGHTS:
                        target = raw + depth * approach + lateral * binormal + height * axis
                        for pitch in PITCHES:
                            count += 1
                            row = {
                                "index": index, "depth_m": depth,
                                "lateral_m": lateral, "height_m": height,
                                "x": float(target[0]), "y": float(target[1]), "z": float(target[2]),
                                "requested_pitch": pitch, "status": "",
                                "actual_pitch": "", "pulse": "", "error": "",
                            }
                            if not client.wait_for_service(timeout_sec=5.0):
                                row["status"] = "SERVICE_TIMEOUT"
                                row["error"] = "service unavailable"
                            else:
                                req = SetRobotPose.Request()
                                req.position = [float(v) for v in target]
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
                                print(
                                    f"[{count}/{total}] c={index} d={depth*1000:.0f} "
                                    f"l={lateral*1000:.0f} h={height*1000:.0f} "
                                    f"target=({target[0]:.3f},{target[1]:.3f},{target[2]:.3f}) "
                                    f"pitch={pitch:.0f} IK pulse={row['pulse']}",
                                    flush=True,
                                )
                            time.sleep(0.08)
        out.parent.mkdir(parents=True, exist_ok=True)
        fields = list(rows[0]) if rows else []
        with out.open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=fields)
            writer.writeheader()
            writer.writerows(rows)
        ik = sum(row["status"] == "IK" for row in rows)
        print(f"Wrote {len(rows)}/{total} rows to {out}; IK={ik}; "
              f"NO_IK={len(rows)-ik}", flush=True)
        print("Safety: no servo command was sent.", flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
