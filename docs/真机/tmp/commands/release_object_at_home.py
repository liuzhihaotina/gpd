#!/usr/bin/env python3
"""home处只释放夹爪。

当前预期：
  ID6~2=[500,600,825,110,500]
  ID1=550（闭合并夹住木块）

只发送 ID1=300（张开）；不发送 ID2~ID6，不移动机械臂。
释放后停止，人工确认木块落下。
"""
import base64
import os
import subprocess
import sys
import time
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

REMOTE = "/tmp/release_object_at_home.py"
LOG = SCRIPT_DIR / "release_object_at_home.log"
EXPECTED_ARM = {6: 500, 5: 600, 4: 825, 3: 110, 2: 500}
EXPECTED_ID1 = 550
RELEASE_ID1 = 300
DURATION = 1.0

if os.environ.get("RELEASE_HOME_INNER") != "1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET

    payload = base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    remote = (
        "docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
        "'export ROS_DOMAIN_ID=100; export need_compile=False; "
        "export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
        "source /opt/ros/humble/setup.zsh; "
        "source /home/ubuntu/ros2_ws/install/setup.zsh; "
        f"printf %s {payload} | base64 -d > {REMOTE}; "
        f"RELEASE_HOME_INNER=1 python3 {REMOTE}'"
    )
    env = os.environ.copy()
    env["SSHPASS"] = ARM_SSH_PASSWORD
    command = [
        "sshpass", "-e", "ssh", "-o", "StrictHostKeyChecking=no",
        "-o", "ConnectTimeout=10", ROBOT_SSH_TARGET, remote,
    ]
    print(f"连接 {ROBOT_SSH_TARGET} / ArmPiUltra", flush=True)
    print("home处只释放ID1：550 -> 300；不移动机械臂。", flush=True)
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
from servo_controller_msgs.msg import ServoPosition, ServosPosition, ServoStateList


def main():
    rclpy.init()
    node = rclpy.create_node("release_object_at_home")
    publisher = node.create_publisher(ServosPosition, "/servo_controller", 1)
    states = {}

    def state_callback(message):
        for item in message.servo_state:
            states[int(item.id)] = int(item.position)

    node.create_subscription(
        ServoStateList, "/controller_manager/servo_states", state_callback, 10
    )
    try:
        deadline = time.time() + 12
        while time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            if all(states.get(sid) is not None for sid in range(1, 7)):
                break
        actual = {sid: states.get(sid) for sid in (6, 5, 4, 3, 2, 1)}
        print("动作前反馈:", actual, flush=True)
        for sid, expected in EXPECTED_ARM.items():
            if actual.get(sid) is None or abs(actual[sid] - expected) > 10:
                raise RuntimeError(
                    f"ID{sid}状态异常：实际={actual.get(sid)}，"
                    f"期望={expected}；拒绝释放"
                )
        if actual.get(1) is None or abs(actual[1] - EXPECTED_ID1) > 8:
            raise RuntimeError(
                f"ID1当前={actual.get(1)}，不是550；拒绝释放"
            )
        deadline = time.time() + 10
        while publisher.get_subscription_count() < 1 and time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if publisher.get_subscription_count() < 1:
            raise RuntimeError("/servo_controller无订阅者")

        message = ServosPosition()
        message.duration = DURATION
        message.position_unit = "pulse"
        item = ServoPosition()
        item.id = 1
        item.position = float(RELEASE_ID1)
        message.position.append(item)
        publisher.publish(message)
        rclpy.spin_once(node, timeout_sec=0.5)
        print("已发送仅ID1=300；ID2~ID6未发送。", flush=True)
        time.sleep(DURATION + 1)
        for _ in range(5):
            rclpy.spin_once(node, timeout_sec=0.2)
        print(
            "动作后反馈:",
            {sid: states.get(sid) for sid in (6, 5, 4, 3, 2, 1)},
            flush=True,
        )
        print("夹爪已释放；机械臂保持home。", flush=True)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
