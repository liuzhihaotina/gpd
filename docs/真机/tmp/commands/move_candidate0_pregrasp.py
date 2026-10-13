#!/usr/bin/env python3
"""开发机入口：candidate 0 预抓取点单步移动。

真实动作：移动到高位 pregrasp，不闭合、不下降到最终 grasp、不回 home。

pregrasp:
  position=[0.234309, 0.017850, 0.112423]
  pitch=50 deg
  ID2 override=440（FK binormal匹配）

只发送 ID6~ID2；ID1 完全不发送。
"""
import base64
import os
import re
import subprocess
import sys
import time
from pathlib import Path

REMOTE = "/tmp/move_candidate0_pregrasp.py"
LOG = Path(__file__).resolve().parent / "move_candidate0_pregrasp.log"
TARGET = [0.234309, 0.017850, 0.112423]
PITCH = 50.0
ID2_OVERRIDE = 440
DURATION = 5.0
HOME = {6: 500, 5: 600, 4: 825, 3: 110, 2: 500}

if os.environ.get("PREGRASP_INNER") != "1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
    payload = base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    remote = (
        "docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
        "'export ROS_DOMAIN_ID=100; export need_compile=False; "
        "export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
        "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
        f"printf %s {payload} | base64 -d > {REMOTE}; "
        f"PREGRASP_INNER=1 python3 {REMOTE}'"
    )
    env = os.environ.copy()
    env["SSHPASS"] = ARM_SSH_PASSWORD
    command = [
        "sshpass", "-e", "ssh", "-o", "StrictHostKeyChecking=no",
        "-o", "ConnectTimeout=10", ROBOT_SSH_TARGET, remote,
    ]
    print(f"连接 {ROBOT_SSH_TARGET} / ArmPiUltra", flush=True)
    print("动作：只移动到 candidate 0 预抓取点；不闭合、不最终下降。", flush=True)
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

# ======================== container-side action ========================
import rclpy
from kinematics_msgs.srv import GetRobotPose
from servo_controller_msgs.msg import ServoPosition, ServosPosition, ServoStateList


def get_pose(node, client):
    if not client.wait_for_service(timeout_sec=5.0):
        raise RuntimeError("/kinematics/get_current_pose 不可用")
    future = client.call_async(GetRobotPose.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=12.0)
    if not future.done() or future.result() is None:
        raise RuntimeError("get_current_pose 超时")
    return future.result().pose


def call_ik_cli(position):
    request = (
        "{position: [%0.8f, %0.8f, %0.8f], pitch: %0.8f, "
        "pitch_range: [%0.8f, %0.8f], resolution: 0.5, duration: 5.0}"
        % (position[0], position[1], position[2], PITCH, PITCH, PITCH)
    )
    result = subprocess.run(
        ["timeout", "20", "ros2", "service", "call",
         "/kinematics/set_pose_target", "kinematics_msgs/srv/SetRobotPose", request],
        capture_output=True, text=True, check=False,
    )
    output = result.stdout + "\n" + result.stderr
    if result.returncode != 0:
        raise RuntimeError("IK CLI失败：\n" + output[-2000:])
    pulse_match = re.search(r"pulse=\[([^\]]*)\]", output)
    rpy_match = re.search(r"rpy=\[([^\]]*)\]", output)
    if not pulse_match or not rpy_match:
        raise RuntimeError("IK响应缺少pulse/rpy：\n" + output[-2000:])
    pulse = [int(float(v.strip())) for v in pulse_match.group(1).split(",") if v.strip()]
    rpy = [float(v.strip()) for v in rpy_match.group(1).split(",") if v.strip()]
    if len(pulse) != 5 or len(rpy) < 2:
        raise RuntimeError(f"IK结果无效：pulse={pulse}, rpy={rpy}")
    if abs(rpy[1] - PITCH) > 1.0:
        raise RuntimeError(f"IK实际pitch={rpy[1]}，不是目标{PITCH}")
    return pulse, rpy


def main():
    rclpy.init()
    node = rclpy.create_node("move_candidate0_pregrasp")
    fk_client = node.create_client(GetRobotPose, "/kinematics/get_current_pose")
    pub = node.create_publisher(ServosPosition, "/servo_controller", 1)
    states = {}

    def state_callback(message):
        for item in message.servo_state:
            states[int(item.id)] = int(item.position)

    node.create_subscription(ServoStateList, "/controller_manager/servo_states",
                             state_callback, 1)
    try:
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.2)
        print("动作前舵机反馈：", {i: states.get(i) for i in (6, 5, 4, 3, 2, 1)}, flush=True)
        for servo_id, expected in HOME.items():
            actual = states.get(servo_id)
            if actual is None or abs(actual - expected) > 25:
                raise RuntimeError(
                    f"ID{servo_id} 不在home附近：实际={actual}，期望={expected}；拒绝预抓取移动"
                )

        pose = get_pose(node, fk_client)
        print(f"动作前FK: x={pose.position.x:.6f} y={pose.position.y:.6f} z={pose.position.z:.6f}", flush=True)
        print(f"预抓取目标: {TARGET}, pitch={PITCH}°", flush=True)
        print(f"ID2最终建议覆盖: {ID2_OVERRIDE}（仅用于最终发送，不改IK位置）", flush=True)

        pulse, rpy = call_ik_cli(TARGET)
        print(f"IK原始pulse ID6,5,4,3,2: {pulse}", flush=True)
        print(f"IK rpy: {rpy}", flush=True)
        pulse[4] = ID2_OVERRIDE
        print(f"发送pulse ID6,5,4,3,2: {pulse}", flush=True)

        deadline = time.time() + 10.0
        while pub.get_subscription_count() < 1 and time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if pub.get_subscription_count() < 1:
            raise RuntimeError("/servo_controller无订阅者，拒绝动作")

        message = ServosPosition()
        message.duration = DURATION
        message.position_unit = "pulse"
        for servo_id, value in zip((6, 5, 4, 3, 2), pulse):
            item = ServoPosition()
            item.id = servo_id
            item.position = float(value)
            message.position.append(item)
        pub.publish(message)
        rclpy.spin_once(node, timeout_sec=0.5)
        print("预抓取动作已发送，等待反馈……", flush=True)
        time.sleep(DURATION + 1.0)
        for _ in range(5):
            rclpy.spin_once(node, timeout_sec=0.2)
        print("动作后舵机反馈：", {i: states.get(i) for i in (6, 5, 4, 3, 2, 1)}, flush=True)
        final = get_pose(node, fk_client)
        print(f"动作后FK: x={final.position.x:.6f} y={final.position.y:.6f} z={final.position.z:.6f}", flush=True)
        print("保持预抓取点；不下降、不闭合、不回home。", flush=True)
        print("请人工观察夹爪是否位于木块上方，再决定下一步。", flush=True)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
