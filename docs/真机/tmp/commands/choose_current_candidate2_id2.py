#!/usr/bin/env python3
"""只读：当前GPD candidate 2的pitch/ID2方向匹配。

自动同步开发机当前 grasps.csv 到容器临时文件。
计算 T_base=home_endpoint@hand2cam@T_cam_grasp，匹配 FK yaxis与GPD binormal。
不发布 /servo_controller，不移动机械臂。
"""
import base64
import csv
import math
import os
import subprocess
import sys
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
REMOTE = "/tmp/choose_current_candidate2_id2.py"
REMOTE_CSV = "/tmp/current_grasps_for_id2.csv"
LOG = SCRIPT_DIR / "choose_current_candidate2_id2.log"
CSV_OUT = SCRIPT_DIR / "choose_current_candidate2_id2.csv"
LOCAL_CSV = Path("/ws/gpd_screenshots/grasps.csv")
PITCH_PULSES = {
    40.0: [530, 404, 852, 405],
    45.0: [530, 386, 799, 350],
    50.0: [530, 360, 735, 291],
    54.0: [530, 328, 667, 238],
    57.0: [530, 290, 587, 184],
}

if os.environ.get("CURRENT_ID2_INNER") != "1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
    payload = base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    csv_payload = base64.b64encode(LOCAL_CSV.read_bytes()).decode("ascii")
    remote = (
        "docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
        "'export ROS_DOMAIN_ID=100; export need_compile=False; "
        "export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
        "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
        "export PYTHONPATH=/home/ubuntu/ros2_ws/src/driver/kinematics:$PYTHONPATH; "
        f"printf %s {payload} | base64 -d > {REMOTE}; "
        f"printf %s {csv_payload} | base64 -d > {REMOTE_CSV}; "
        f"CURRENT_ID2_INNER=1 python3 {REMOTE}; "
        "rc=$?; if [ -f /tmp/choose_current_candidate2_id2.csv ]; then printf __CSV_BEGIN__; "
        "base64 /tmp/choose_current_candidate2_id2.csv; printf __CSV_END__; fi; exit $rc'"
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
    text = "".join(lines); LOG.write_text(text, encoding="utf-8")
    a = text.find("__CSV_BEGIN__") + len("__CSV_BEGIN__")
    b = text.find("__CSV_END__", a)
    if a >= len("__CSV_BEGIN__") and b > a:
        CSV_OUT.write_bytes(base64.b64decode("".join(text[a:b].split())))
        print(f"CSV：{CSV_OUT}")
    print(f"日志：{LOG}")
    raise SystemExit(rc)

import numpy as np
from kinematics.transform import pulse2angle
from kinematics.forward_kinematics import ForwardKinematics
sys.path.insert(0, "/home/ubuntu/gpd/aurora930_ros2_pcd_bridge")
from gpd_pose_to_arm import grasp_to_matrix, load_grasps, load_matrix_yaml, quat_to_matrix

ID2_VALUES = list(range(400, 561, 5))
CAMERA_INFO = "/home/ubuntu/ros2_ws/src/peripherals/config/camera_info.yaml"
ENDPOINT = quat_to_matrix(
    0.1311233567, 0.0, 0.1016408255,
    0.8763066800, 0.0, 0.4817536741, 0.0,
)


def normalize(v):
    return v / np.linalg.norm(v)


def angle_abs(a, b):
    return math.degrees(math.acos(float(np.clip(abs(np.dot(normalize(a), normalize(b))), -1, 1))))


def main():
    grasps = load_grasps(REMOTE_CSV)
    matches = [g for g in grasps if int(g["index"]) == 2]
    if not matches:
        raise RuntimeError("当前CSV没有 index=2")
    g = matches[0]
    hand2cam = load_matrix_yaml(CAMERA_INFO, key="hand2cam_tf_matrix")
    t_base = ENDPOINT @ hand2cam @ grasp_to_matrix(g)
    desired = normalize(t_base[:3, 1])
    print("READ-ONLY current candidate 2 ID2 orientation scan")
    print("No /servo_controller message will be published.")
    print("candidate 2 desired base binormal:", np.round(desired, 6).tolist())
    print("base position:", np.round(t_base[:3, 3], 6).tolist())

    fk = ForwardKinematics(debug=False)
    rows = []
    for pitch, base in PITCH_PULSES.items():
        best = None
        for id2 in ID2_VALUES:
            result = fk.get_fk(pulse2angle(base + [id2]))
            if not result:
                continue
            q = result[1]
            x, y, z, w = q.x, q.y, q.z, q.w
            r = np.array([
                [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
            ])
            approach = r[:, 0]
            target = desired - approach * np.dot(desired, approach)
            if np.linalg.norm(target) < 1e-8:
                continue
            target = normalize(target)
            error = angle_abs(r[:, 1], target)
            row = {"pitch": pitch, "id2": id2, "error_deg": error,
                   "approach_dot": float(np.dot(approach, desired))}
            rows.append(row)
            if best is None or error < best["error_deg"]:
                best = row
        print(f"pitch={pitch:.0f} best={best}", flush=True)

    with open("/tmp/choose_current_candidate2_id2.csv", "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=["pitch", "id2", "error_deg", "approach_dot"])
        writer.writeheader(); writer.writerows(rows)
    print("Safety: no servo command was sent.")


if __name__ == "__main__":
    raise SystemExit(main())
