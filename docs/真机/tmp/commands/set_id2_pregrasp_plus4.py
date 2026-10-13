#!/usr/bin/env python3
"""开发机入口：高位 pregrasp 只顺时针增加 ID2 约4°。

当前 ID2=542；目标 ID2=559（约+4.1°，1 pulse≈0.24°）。
只发送 ID2；ID1不发送；不改变XYZ，不下降，不闭合，不回home。
"""
import base64, os, subprocess, sys, time
from pathlib import Path

TARGET_ID2 = 559
EXPECTED_ID2 = 542
REMOTE = "/tmp/set_id2_pregrasp_plus4.py"
LOG = Path(__file__).resolve().parent / "set_id2_pregrasp_plus4.log"

if os.environ.get("ID2_PLUS4_INNER") != "1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
    payload = base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    remote = (
        "docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
        "'export ROS_DOMAIN_ID=100; export need_compile=False; "
        "export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
        "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
        f"printf %s {payload} | base64 -d > {REMOTE}; "
        f"ID2_PLUS4_INNER=1 python3 {REMOTE}'"
    )
    env = os.environ.copy()
    env["SSHPASS"] = ARM_SSH_PASSWORD
    command = [
        "sshpass", "-e", "ssh", "-o", "StrictHostKeyChecking=no",
        "-o", "ConnectTimeout=10", ROBOT_SSH_TARGET, remote,
    ]
    print(f"连接 {ROBOT_SSH_TARGET} / ArmPiUltra", flush=True)
    print("高位只调整ID2：542 -> 559，约顺时针4°。", flush=True)
    lines = []
    with subprocess.Popen(command, env=env, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, text=True, bufsize=1) as proc:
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
    node = rclpy.create_node("set_id2_pregrasp_plus4")
    fk = node.create_client(GetRobotPose, "/kinematics/get_current_pose")
    pub = node.create_publisher(ServosPosition, "/servo_controller", 1)
    states = {}

    def callback(message):
        for item in message.servo_state:
            states[int(item.id)] = int(item.position)

    node.create_subscription(ServoStateList, "/controller_manager/servo_states", callback, 1)
    try:
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=.2)
        actual = {i: states.get(i) for i in (6, 5, 4, 3, 2, 1)}
        print("动作前反馈:", actual, flush=True)
        if actual.get(2) is None or abs(actual[2] - EXPECTED_ID2) > 5:
            raise RuntimeError(f"ID2当前={actual.get(2)}，不是预期542，拒绝动作")
        pose = get_pose(node, fk)
        print(f"动作前FK: x={pose.position.x:.6f} y={pose.position.y:.6f} z={pose.position.z:.6f}", flush=True)

        deadline = time.time() + 10
        while pub.get_subscription_count() < 1 and time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=.2)
        if pub.get_subscription_count() < 1:
            raise RuntimeError("/servo_controller无订阅者")

        message = ServosPosition()
        message.duration = 3.0
        message.position_unit = "pulse"
        item = ServoPosition()
        item.id = 2
        item.position = float(TARGET_ID2)
        message.position.append(item)
        pub.publish(message)
        rclpy.spin_once(node, timeout_sec=.5)
        print("已发送仅ID2=559，等待反馈", flush=True)
        time.sleep(4)
        for _ in range(5):
            rclpy.spin_once(node, timeout_sec=.2)
        print("动作后反馈:", {i: states.get(i) for i in (6, 5, 4, 3, 2, 1)}, flush=True)
        pose = get_pose(node, fk)
        print(f"动作后FK: x={pose.position.x:.6f} y={pose.position.y:.6f} z={pose.position.z:.6f}", flush=True)
        print("保持高位pregrasp；不下降、不闭合、不回home。", flush=True)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
