#!/usr/bin/env python3
"""从标准 home 恢复到 candidate 0 高位 pregrasp。

只恢复机械臂 ID6~ID2，不控制夹爪 ID1。
不直接恢复低位抓取姿态；到高位后停止人工确认。

home：ID6~2=[500,600,825,110,500]
高位 pregrasp：ID6~2=[540,393,675,240,559]
"""
import base64
import os
import subprocess
import time
from pathlib import Path

REMOTE = "/tmp/restore_candidate0_pregrasp.py"
LOG = Path(__file__).resolve().parent / "restore_candidate0_pregrasp.log"
HOME = {6: 500, 5: 600, 4: 825, 3: 110, 2: 500}
TARGET = {6: 540, 5: 393, 4: 675, 3: 240, 2: 559}
DURATION = 6.0

if os.environ.get("RESTORE_PREGRASP_INNER") != "1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET

    payload = base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    remote = (
        "docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
        "'export ROS_DOMAIN_ID=100; export need_compile=False; "
        "export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
        "source /opt/ros/humble/setup.zsh; "
        "source /home/ubuntu/ros2_ws/install/setup.zsh; "
        f"printf %s {payload} | base64 -d > {REMOTE}; "
        f"RESTORE_PREGRASP_INNER=1 python3 {REMOTE}'"
    )
    env = os.environ.copy()
    env["SSHPASS"] = ARM_SSH_PASSWORD
    command = [
        "sshpass", "-e", "ssh", "-o", "StrictHostKeyChecking=no",
        "-o", "ConnectTimeout=10", ROBOT_SSH_TARGET, remote,
    ]
    print(f"连接 {ROBOT_SSH_TARGET} / ArmPiUltra", flush=True)
    print("从home恢复到高位pregrasp；不下降、不闭合。", flush=True)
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
from servo_controller_msgs.msg import ServoPosition, ServosPosition, ServoStateList


def get_pose(node, client):
    if not client.wait_for_service(timeout_sec=5):
        raise RuntimeError("get_current_pose不可用")
    future = client.call_async(GetRobotPose.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=12)
    if not future.done() or future.result() is None:
        raise RuntimeError("get_current_pose超时")
    return future.result().pose


def main():
    rclpy.init()
    node = rclpy.create_node("restore_candidate0_pregrasp")
    pose_client = node.create_client(GetRobotPose, "/kinematics/get_current_pose")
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
        for sid, expected in HOME.items():
            if actual.get(sid) is None or abs(actual[sid] - expected) > 8:
                raise RuntimeError(
                    f"ID{sid}不是home：实际={actual.get(sid)}，"
                    f"期望={expected}；拒绝恢复pregrasp"
                )
        if actual.get(1) is None:
            raise RuntimeError("ID1反馈缺失；拒绝动作")
        pose = get_pose(node, pose_client)
        print(
            f"动作前FK: x={pose.position.x:.6f} "
            f"y={pose.position.y:.6f} z={pose.position.z:.6f}",
            flush=True,
        )
        deadline = time.time() + 10
        while publisher.get_subscription_count() < 1 and time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if publisher.get_subscription_count() < 1:
            raise RuntimeError("/servo_controller无订阅者")

        message = ServosPosition()
        message.duration = DURATION
        message.position_unit = "pulse"
        for sid in (6, 5, 4, 3, 2):
            item = ServoPosition()
            item.id = sid
            item.position = float(TARGET[sid])
            message.position.append(item)
        publisher.publish(message)
        rclpy.spin_once(node, timeout_sec=0.5)
        print("高位pregrasp动作已发送；ID1未发送", flush=True)
        time.sleep(DURATION + 1)
        for _ in range(5):
            rclpy.spin_once(node, timeout_sec=0.2)
        print(
            "动作后反馈:",
            {sid: states.get(sid) for sid in (6, 5, 4, 3, 2, 1)},
            flush=True,
        )
        pose = get_pose(node, pose_client)
        print(
            f"动作后FK: x={pose.position.x:.6f} "
            f"y={pose.position.y:.6f} z={pose.position.z:.6f}",
            flush=True,
        )
        print("保持高位pregrasp；等待人工确认；不下降、不闭合、不回home。", flush=True)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
