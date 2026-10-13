#!/usr/bin/env python3
"""开发机入口：ID2 腕部 ±90° 单步方向验证。

用法：
  python3 test_id2_yaw_90_step.py ccw   # 逆时针约90°，ID2=125
  python3 test_id2_yaw_90_step.py home  # 回中位，ID2=500
  python3 test_id2_yaw_90_step.py cw    # 顺时针约90°，ID2=875

安全约束：
- ccw/cw 只能从 ID2≈500 开始；禁止从一端直接转到另一端。
- ID6/5/4/3 必须在 home 附近。
- 只发送 ID6~2；ID1 完全不发送。
- 每次只执行一个动作，不自动循环。
"""

import base64
import os
import subprocess
import sys
from pathlib import Path

MODES = {"ccw": 125, "home": 500, "cw": 875}
if len(sys.argv) != 2 or sys.argv[1].lower() not in MODES:
    raise SystemExit("用法：python3 test_id2_yaw_90_step.py ccw|home|cw")
MODE = sys.argv[1].lower()
TARGET_ID2 = MODES[MODE]

REMOTE = "/tmp/test_id2_yaw_90_step.py"
LOG = Path(__file__).resolve().parent / f"test_id2_yaw_90_{MODE}.log"

if os.environ.get("ID2_YAW90_INNER") != "1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET

    payload = base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    remote = (
        "docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
        "'export ROS_DOMAIN_ID=100; export need_compile=False; "
        "export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
        "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
        f"printf %s {payload} | base64 -d > {REMOTE}; "
        f"ID2_YAW90_INNER=1 python3 {REMOTE} {MODE}'"
    )
    env = os.environ.copy()
    env["SSHPASS"] = ARM_SSH_PASSWORD
    command = [
        "sshpass", "-e", "ssh",
        "-o", "StrictHostKeyChecking=no",
        "-o", "ConnectTimeout=10",
        ROBOT_SSH_TARGET,
        remote,
    ]
    expected = {"ccw": "逆时针约90°", "home": "回中位0°", "cw": "顺时针约90°"}[MODE]
    print(f"连接 {ROBOT_SSH_TARGET} / ArmPiUltra", flush=True)
    print(f"动作：{expected}；目标 ID2={TARGET_ID2}", flush=True)
    print("确认信息：机械臂安全高度、纸面无碰撞、周围无障碍。", flush=True)
    lines = []
    with subprocess.Popen(
        command, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, bufsize=1,
    ) as process:
        assert process.stdout is not None
        for line in process.stdout:
            print(line, end="", flush=True)
            lines.append(line)
        returncode = process.wait()
    LOG.write_text("".join(lines), encoding="utf-8")
    print(f"日志：{LOG}")
    raise SystemExit(returncode)

# ======================== container-side one-step action ========================
import time

import rclpy
from kinematics_msgs.srv import GetRobotPose
from servo_controller_msgs.msg import ServoPosition, ServosPosition, ServoStateList

HOME = {6: 500, 5: 600, 4: 825, 3: 110}
DURATION = 5.0


def get_pose(node, client):
    if not client.wait_for_service(timeout_sec=5.0):
        raise RuntimeError("/kinematics/get_current_pose 不可用")
    future = client.call_async(GetRobotPose.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=12.0)
    if not future.done() or future.result() is None:
        raise RuntimeError("get_current_pose 超时")
    return future.result().pose


def main():
    rclpy.init()
    node = rclpy.create_node("test_id2_yaw_90_one_step")
    pose_client = node.create_client(GetRobotPose, "/kinematics/get_current_pose")
    publisher = node.create_publisher(ServosPosition, "/servo_controller", 1)
    states = {}

    def state_callback(message):
        for item in message.servo_state:
            states[int(item.id)] = int(item.position)

    node.create_subscription(
        ServoStateList, "/controller_manager/servo_states", state_callback, 1
    )
    try:
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.2)
        current = {servo_id: states.get(servo_id) for servo_id in (6, 5, 4, 3, 2, 1)}
        print("动作前舵机反馈：", current, flush=True)

        for servo_id, expected in HOME.items():
            actual = states.get(servo_id)
            if actual is None:
                raise RuntimeError(f"缺少 ID{servo_id} 反馈")
            if abs(actual - expected) > 25:
                raise RuntimeError(
                    f"ID{servo_id} 不在 home 附近：实际={actual}，期望={expected}"
                )

        current_id2 = states.get(2)
        if current_id2 is None:
            raise RuntimeError("缺少 ID2 反馈")
        if MODE != "home" and abs(current_id2 - 500) > 25:
            raise RuntimeError(
                f"{MODE} 必须从 ID2≈500 开始；当前={current_id2}。先执行 home。"
            )
        if abs(current_id2 - TARGET_ID2) <= 3:
            print("ID2 已在目标附近，拒绝重复动作。", flush=True)
            return 0

        pose = get_pose(node, pose_client)
        print(
            f"动作前 FK: x={pose.position.x:.6f} "
            f"y={pose.position.y:.6f} z={pose.position.z:.6f}",
            flush=True,
        )
        expected_angle = (TARGET_ID2 - 500) * 0.24
        observed_direction = "逆时针" if TARGET_ID2 < 500 else "顺时针" if TARGET_ID2 > 500 else "中位"
        print(
            f"ID2: {current_id2} -> {TARGET_ID2}; "
            f"理论角={expected_angle:+.1f}°；预期俯视方向={observed_direction}",
            flush=True,
        )
        print("ID1 不发送；夹爪开合状态不变。", flush=True)

        deadline = time.time() + 10.0
        while publisher.get_subscription_count() < 1 and time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if publisher.get_subscription_count() < 1:
            raise RuntimeError("/servo_controller 无订阅者，拒绝动作")

        message = ServosPosition()
        message.duration = DURATION
        message.position_unit = "pulse"
        for servo_id, value in (
            (6, 500), (5, 600), (4, 825), (3, 110), (2, TARGET_ID2)
        ):
            item = ServoPosition()
            item.id = servo_id
            item.position = float(value)
            message.position.append(item)
        publisher.publish(message)
        rclpy.spin_once(node, timeout_sec=0.5)
        print("动作已发送，等待反馈……", flush=True)
        time.sleep(DURATION + 1.0)
        for _ in range(5):
            rclpy.spin_once(node, timeout_sec=0.2)

        final = {servo_id: states.get(servo_id) for servo_id in (6, 5, 4, 3, 2, 1)}
        print("动作后舵机反馈：", final, flush=True)
        if final.get(2) is None or abs(final[2] - TARGET_ID2) > 5:
            raise RuntimeError(
                f"ID2 未到目标：实际={final.get(2)}，目标={TARGET_ID2}"
            )
        pose = get_pose(node, pose_client)
        print(
            f"动作后 FK: x={pose.position.x:.6f} "
            f"y={pose.position.y:.6f} z={pose.position.z:.6f}",
            flush=True,
        )
        if MODE == "home":
            print("ID2 已恢复中位。", flush=True)
        else:
            print("观察：夹爪是否与纸上前后线近似垂直（约90°）。", flush=True)
            print("观察完成后必须单独执行 home，再测试另一方向。", flush=True)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
