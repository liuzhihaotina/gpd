#!/usr/bin/env python3
"""只读扫描当前 grasps.csv 候选的严格 ArmPi IK。

使用 home endpoint；不发布 servo，不移动机械臂。
扫描候选0~4和pitch=40/45/50/54/57度，检查实际rpy pitch。
"""
import base64
import csv
import os
import re
import subprocess
import sys
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
REMOTE = "/tmp/scan_current_grasps_strict_ik.py"
LOG = SCRIPT_DIR / "scan_current_grasps_strict_ik.log"
CSV_OUT = SCRIPT_DIR / "scan_current_grasps_strict_ik.csv"
CSV_PATH = "/tmp/current_grasps.csv"
CAMERA_INFO = "/home/ubuntu/ros2_ws/src/peripherals/config/camera_info.yaml"
PITCHES = (40.0, 45.0, 50.0, 54.0, 57.0)

if os.environ.get("CURRENT_STRICT_IK_INNER") != "1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
    payload = base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    csv_payload = base64.b64encode(Path("/ws/gpd_screenshots/grasps.csv").read_bytes()).decode("ascii")
    remote = (
        "docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
        "'export ROS_DOMAIN_ID=100; export need_compile=False; "
        "export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
        "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
        f"printf %s {payload} | base64 -d > {REMOTE}; "
        f"printf %s {csv_payload} | base64 -d > {CSV_PATH}; "
        f"CURRENT_STRICT_IK_INNER=1 python3 {REMOTE}'"
    )
    env = os.environ.copy(); env["SSHPASS"] = ARM_SSH_PASSWORD
    command = ["sshpass", "-e", "ssh", "-o", "StrictHostKeyChecking=no",
               "-o", "ConnectTimeout=10", ROBOT_SSH_TARGET, remote]
    lines = []
    with subprocess.Popen(command, env=env, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, text=True, bufsize=1) as proc:
        assert proc.stdout is not None
        for line in proc.stdout:
            print(line, end="", flush=True); lines.append(line)
        rc = proc.wait()
    text = "".join(lines)
    LOG.write_text(text, encoding="utf-8")
    marker_a, marker_b = "__CSV_BEGIN__", "__CSV_END__"
    a, b = text.find(marker_a), text.find(marker_b)
    if a >= 0 and b > a:
        import base64 as b64
        CSV_OUT.write_bytes(b64.b64decode("".join(text[a+len(marker_a):b].split())))
        print(f"CSV：{CSV_OUT}")
    print(f"日志：{LOG}")
    raise SystemExit(rc)

import base64 as b64


import sys
sys.path.insert(0, "/home/ubuntu/gpd/aurora930_ros2_pcd_bridge")
from gpd_pose_to_arm import grasp_to_matrix, decompose_to_arm, load_matrix_yaml, quat_to_matrix


def call_ik(x, y, z, pitch):
    request = ("{position: [%0.8f, %0.8f, %0.8f], pitch: %0.8f, "
               "pitch_range: [%0.8f, %0.8f], resolution: 0.5, duration: 2.0}"
               % (x, y, z, pitch, pitch, pitch))
    result = subprocess.run(["timeout", "20", "ros2", "service", "call",
                             "/kinematics/set_pose_target",
                             "kinematics_msgs/srv/SetRobotPose", request],
                            capture_output=True, text=True)
    out = result.stdout + "\n" + result.stderr
    pm = re.search(r"pulse=\[([^\]]*)\]", out, re.S)
    rm = re.search(r"rpy=\[([^\]]*)\]", out, re.S)
    if not pm or not rm:
        return [], [], "REJECT"
    pulse = [int(float(v.strip())) for v in pm.group(1).split(",") if v.strip()]
    rpy = [float(v.strip()) for v in rm.group(1).split(",") if v.strip()]
    ok = len(pulse) == 5 and len(rpy) >= 2 and abs(rpy[1] - pitch) <= 1.0
    return pulse, rpy, "IK_OK" if ok else "PITCH_REJECT"


def main():
    endpoint = quat_to_matrix(
        0.1311233567, 0.0, 0.1016408255,
        0.8763066800, 0.0, 0.4817536741, 0.0,
    )
    hand2cam = load_matrix_yaml(CAMERA_INFO, key="hand2cam_tf_matrix")
    rows = []
    with open(CSV_PATH, newline="") as f:
        grasps = list(csv.DictReader(f))
    print("READ-ONLY current strict IK scan")
    print("No /servo_controller message will be published.")
    print("Coordinate chain: home endpoint @ hand2cam @ camera grasp")
    for g in grasps[:5]:
        idx = int(g["index"])
        import numpy as np
        fields = {k: float(v) if k != "index" else int(v) for k, v in g.items()}
        dtype = [
            ("px", "f8"), ("py", "f8"), ("pz", "f8"),
            ("approach_x", "f8"), ("approach_y", "f8"), ("approach_z", "f8"),
            ("binormal_x", "f8"), ("binormal_y", "f8"), ("binormal_z", "f8"),
            ("axis_x", "f8"), ("axis_y", "f8"), ("axis_z", "f8"),
            ("grasp_width", "f8"), ("score", "f8"), ("index", "i4")
        ]
        record = np.zeros((), dtype=dtype)
        for name, value in fields.items():
            if name in record.dtype.names:
                record[name] = value
        t_cam = grasp_to_matrix(record)
        converted = decompose_to_arm(endpoint @ hand2cam @ t_cam)
        x, y, z = [float(v) for v in converted["position"]]
        print(f"candidate={idx} base_pos=({x:.4f},{y:.4f},{z:.4f}) "
              f"gpd_pitch={converted['pitch_deg']:.1f} "
              f"yaw={converted['yaw_deg']:.1f} roll_lost={converted['roll_lost_deg']:.1f}")
        for pitch in PITCHES:
            pulse, rpy, status = call_ik(x, y, z, pitch)
            row = {"index": idx, "x": x, "y": y, "z": z,
                   "requested_pitch": pitch, "status": status,
                   "pulse": pulse, "actual_rpy": rpy}
            rows.append(row)
            print(f"  pitch={pitch:.0f} {status} pulse={pulse} rpy={rpy}", flush=True)
    with open("/tmp/scan_current_grasps_strict_ik.csv", "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["index", "x", "y", "z", "requested_pitch", "status", "pulse", "actual_rpy"])
        for row in rows:
            writer.writerow([row[k] for k in ("index", "x", "y", "z", "requested_pitch", "status", "pulse", "actual_rpy")])
    print("Safety: no servo command was sent.")


if __name__ == "__main__":
    main()
