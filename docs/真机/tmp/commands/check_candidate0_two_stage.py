#!/usr/bin/env python3
"""开发机入口：只计算 candidate 0 两段抓取 IK，不移动机械臂。

阶段：
  1. pregrasp：最终目标沿反向 approach 退30mm；
  2. grasp：candidate 0 的工具偏移假设 depth=30mm,height=-20mm。

只调用 /kinematics/set_pose_target；绝不发布 /servo_controller。
输出 ID6~ID2 IK pulse，并显示 ID2 yaw修正建议=440，但不执行。
"""
import base64
import os
import subprocess
import sys
from pathlib import Path

REMOTE = "/tmp/check_candidate0_two_stage.py"
LOG = Path(__file__).resolve().parent / "check_candidate0_two_stage.log"

if os.environ.get("TWO_STAGE_INNER") != "1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
    payload = base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    remote = (
        "docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
        "'export ROS_DOMAIN_ID=100; export need_compile=False; "
        "export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
        "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
        f"printf %s {payload} | base64 -d > {REMOTE}; "
        f"TWO_STAGE_INNER=1 python3 {REMOTE}'"
    )
    env = os.environ.copy()
    env["SSHPASS"] = ARM_SSH_PASSWORD
    cmd = [
        "sshpass", "-e", "ssh", "-o", "StrictHostKeyChecking=no",
        "-o", "ConnectTimeout=10", ROBOT_SSH_TARGET, remote,
    ]
    print(f"连接 {ROBOT_SSH_TARGET} / ArmPiUltra", flush=True)
    print("只计算两段IK；不会移动机械臂。", flush=True)
    lines = []
    with subprocess.Popen(cmd, env=env, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, text=True, bufsize=1) as proc:
        assert proc.stdout is not None
        for line in proc.stdout:
            print(line, end="", flush=True)
            lines.append(line)
        rc = proc.wait()
    LOG.write_text("".join(lines), encoding="utf-8")
    print(f"日志：{LOG}")
    raise SystemExit(rc)

# ======================== container-side read-only IK ========================
import math
import re
import subprocess
import sys
import rclpy
import numpy as np
from kinematics_msgs.srv import SetRobotPose

sys.path.insert(0, "/home/ubuntu/gpd/aurora930_ros2_pcd_bridge")
from gpd_pose_to_arm import grasp_to_matrix, load_grasps, load_matrix_yaml, quat_to_matrix

CSV = "/home/ubuntu/gpd/gpd_screenshots/grasps.csv"
CAMERA_INFO = "/home/ubuntu/ros2_ws/src/peripherals/config/camera_info.yaml"
PITCH = 50.0
ID2_YAW_PULSE = 440
TOOL_DEPTH = 0.030
TOOL_HEIGHT = -0.020
PREGRASP_BACKOFF = 0.030
ENDPOINT = quat_to_matrix(
    0.13112335668766778, 0.0, 0.10164082547783326,
    0.8763066800438637, 0.0, 0.48175367410171527, 0.0,
)


def call_ik_cli(position):
    request = (
        "{position: [%0.8f, %0.8f, %0.8f], pitch: %0.8f, "
        "pitch_range: [%0.8f, %0.8f], resolution: 0.5, duration: 5.0}"
        % (position[0], position[1], position[2], PITCH, PITCH, PITCH)
    )
    result = subprocess.run(
        ["timeout", "20", "ros2", "service", "call", "/kinematics/set_pose_target",
         "kinematics_msgs/srv/SetRobotPose", request],
        capture_output=True, text=True, check=False,
    )
    output = result.stdout + "\n" + result.stderr
    if result.returncode != 0:
        return None, output
    pulse_match = re.search(r"pulse=\[([^\]]*)\]", output)
    rpy_match = re.search(r"rpy=\[([^\]]*)\]", output)
    if not pulse_match or not rpy_match:
        return None, output
    try:
        pulse = [int(float(v.strip())) for v in pulse_match.group(1).split(",") if v.strip()]
        rpy = [float(v.strip()) for v in rpy_match.group(1).split(",") if v.strip()]
    except ValueError:
        return None, output
    return (pulse, rpy), output


def main():
    grasps = load_grasps(CSV)
    if len(grasps) < 1:
        raise RuntimeError("grasps.csv 没有候选")
    hand2cam = load_matrix_yaml(CAMERA_INFO, key="hand2cam_tf_matrix")
    T = ENDPOINT @ hand2cam @ grasp_to_matrix(grasps[0])
    raw = T[:3, 3]
    frame = T[:3, :3]
    approach = frame[:, 0]
    axis = frame[:, 2]
    grasp_target = raw + TOOL_DEPTH * approach + TOOL_HEIGHT * axis
    pregrasp_target = grasp_target - PREGRASP_BACKOFF * approach

    print("READ-ONLY two-stage IK check")
    print("No /servo_controller message will be published.")
    print("candidate=0")
    print("raw_base:", np.round(raw, 6).tolist())
    print("approach_base:", np.round(approach, 6).tolist())
    print("grasp target = raw + 30mm*approach - 20mm*axis:",
          np.round(grasp_target, 6).tolist())
    print("pregrasp target = grasp target - 30mm*approach:",
          np.round(pregrasp_target, 6).tolist())
    print(f"requested pitch={PITCH:.1f}°; suggested ID2 after orientation matching={ID2_YAW_PULSE}")

    for name, position in (("pregrasp", pregrasp_target), ("grasp", grasp_target)):
        result, raw_output = call_ik_cli(position)
        if result is None:
            print(f"{name}: CLI_IK_ERROR")
            print(raw_output[-2000:])
            continue
        pulse, rpy = result
        actual_pitch = rpy[1] if len(rpy) >= 2 else None
        status = "IK_OK" if len(pulse) == 5 and actual_pitch is not None and abs(actual_pitch - PITCH) <= 1.0 else "IK_REJECT"
        print(f"{name}: {status}")
        print(f"  pulse ID6,5,4,3,2 = {pulse}")
        print(f"  actual_pitch={actual_pitch} rpy={rpy}")
        print(f"  suggested final ID2 override={ID2_YAW_PULSE} (not sent)")
    print("Safety: no servo command was sent.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
