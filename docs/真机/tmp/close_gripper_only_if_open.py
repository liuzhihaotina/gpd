#!/usr/bin/env python3
"""candidate 0：仅在 ID1 明确未闭合时发送闭合命令。

当前最终机械臂预期：ID6~2=[538,365,885,478,513]。
项目约定：ID1=300 张开，ID1=500 闭合。

安全策略：
  - 检查 ID6~2，状态不符则拒绝。
  - ID1=500±8：判定已闭合，拒绝重复动作。
  - ID1明显低于500：发送仅ID1=500。
  - 不发送ID6~2，不抬升，不回home。
"""
import base64
import os
import subprocess
import sys
import time
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
COMMANDS_DIR = SCRIPT_DIR / "commands"
for import_dir in (SCRIPT_DIR, COMMANDS_DIR):
    if str(import_dir) not in sys.path:
        sys.path.insert(0, str(import_dir))

REMOTE = "/tmp/close_gripper_only_if_open.py"
LOG = Path(__file__).resolve().parent / "close_gripper_only_if_open.log"
EXPECTED_ARM = {6: 538, 5: 365, 4: 885, 3: 478, 2: 513}
CLOSED = 500
DURATION = 1.0

if os.environ.get("CLOSE_ONLY_INNER") != "1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET

    payload = base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    remote = (
        "docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
        "'export ROS_DOMAIN_ID=100; export need_compile=False; "
        "export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
        "source /opt/ros/humble/setup.zsh; "
        "source /home/ubuntu/ros2_ws/install/setup.zsh; "
        f"printf %s {payload} | base64 -d > {REMOTE}; "
        f"CLOSE_ONLY_INNER=1 python3 {REMOTE}'"
    )
    env = os.environ.copy()
    env["SSHPASS"] = ARM_SSH_PASSWORD
    command = [
        "sshpass", "-e", "ssh", "-o", "StrictHostKeyChecking=no",
        "-o", "ConnectTimeout=10", ROBOT_SSH_TARGET, remote,
    ]
    print(f"连接 {ROBOT_SSH_TARGET} / ArmPiUltra", flush=True)
    print("只检查ID1；不移动机械臂、不抬升、不回home。", flush=True)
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
    node = rclpy.create_node("close_gripper_only_if_open")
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
                    f"期望={expected}；拒绝闭合"
                )
        gripper = actual.get(1)
        if gripper is None:
            raise RuntimeError("ID1反馈缺失；拒绝闭合")
        if abs(gripper - CLOSED) <= 8:
            print(
                "拒绝：ID1已经接近500，按当前约定已是闭合状态。"
                "未发送任何servo命令。",
                flush=True,
            )
            print("请人工确认两指是否已夹住木块；不要重复闭合。", flush=True)
            return 2
        if gripper > CLOSED:
            raise RuntimeError(f"ID1={gripper}超过闭合基准500，拒绝动作")
        if publisher.get_subscription_count() < 1:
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
        item.position = float(CLOSED)
        message.position.append(item)
        publisher.publish(message)
        rclpy.spin_once(node, timeout_sec=0.5)
        print("已发送仅ID1=500；机械臂关节未发送。", flush=True)
        time.sleep(DURATION + 1)
        for _ in range(5):
            rclpy.spin_once(node, timeout_sec=0.2)
        print(
            "动作后反馈:",
            {sid: states.get(sid) for sid in (6, 5, 4, 3, 2, 1)},
            flush=True,
        )
        print("保持抓取高度；不抬升、不回home。", flush=True)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
