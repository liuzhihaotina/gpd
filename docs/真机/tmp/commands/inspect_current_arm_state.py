#!/usr/bin/env python3
"""只读读取 ArmPi 当前舵机反馈和 FK。
不发布 /servo_controller，不移动机械臂。
"""
import base64
import os
import subprocess
import time
from pathlib import Path

REMOTE = "/tmp/inspect_current_arm_state.py"
LOG = Path(__file__).resolve().parent / "inspect_current_arm_state.log"

if os.environ.get("INSPECT_ARM_STATE_INNER") != "1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET

    payload = base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    remote = (
        "docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
        "'export ROS_DOMAIN_ID=100; export need_compile=False; "
        "export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
        "source /opt/ros/humble/setup.zsh; "
        "source /home/ubuntu/ros2_ws/install/setup.zsh; "
        f"printf %s {payload} | base64 -d > {REMOTE}; "
        f"INSPECT_ARM_STATE_INNER=1 python3 {REMOTE}'"
    )
    env = os.environ.copy()
    env["SSHPASS"] = ARM_SSH_PASSWORD
    command = [
        "sshpass", "-e", "ssh", "-o", "StrictHostKeyChecking=no",
        "-o", "ConnectTimeout=10", ROBOT_SSH_TARGET, remote,
    ]
    lines = []
    with subprocess.Popen(
        command, env=env, stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT, text=True, bufsize=1,
    ) as proc:
        assert proc.stdout is not None
        for line in proc.stdout:
            print(line, end="", flush=True)
            lines.append(line)
        rc = proc.wait()
    LOG.write_text("".join(lines), encoding="utf-8")
    print(f"日志：{LOG}")
    raise SystemExit(rc)

import rclpy
from kinematics_msgs.srv import GetRobotPose
from servo_controller_msgs.msg import ServoStateList


def main():
    rclpy.init()
    node = rclpy.create_node("inspect_current_arm_state")
    client = node.create_client(GetRobotPose, "/kinematics/get_current_pose")
    states = {}

    def callback(message):
        for item in message.servo_state:
            states[int(item.id)] = int(item.position)

    node.create_subscription(
        ServoStateList, "/controller_manager/servo_states", callback, 10
    )
    try:
        print("READ-ONLY current ArmPi state", flush=True)
        print("No /servo_controller message will be published.", flush=True)
        deadline = time.time() + 12
        while time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            if all(states.get(sid) is not None for sid in range(1, 7)):
                break
        print("servo_states:", {sid: states.get(sid) for sid in (6, 5, 4, 3, 2, 1)}, flush=True)
        if not client.wait_for_service(timeout_sec=5):
            raise RuntimeError("/kinematics/get_current_pose不可用")
        future = client.call_async(GetRobotPose.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=12)
        if not future.done() or future.result() is None:
            raise RuntimeError("get_current_pose超时")
        pose = future.result().pose
        print(
            f"FK: x={pose.position.x:.6f} y={pose.position.y:.6f} "
            f"z={pose.position.z:.6f}",
            flush=True,
        )
        print(
            f"FK quaternion: w={pose.orientation.w:.9f} "
            f"x={pose.orientation.x:.9f} y={pose.orientation.y:.9f} "
            f"z={pose.orientation.z:.9f}",
            flush=True,
        )
        print("home reference ID6~2=[500,600,825,110,500]", flush=True)
        print("Safety: no servo command was sent.", flush=True)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
