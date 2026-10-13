#!/usr/bin/env python3
"""candidate 0：按物体半高做最后一次受限下降。

当前实际 FK约：[0.262465, 0.052350, 0.016853]
当前 ID6~2=[547,367,877,468,534]
读取 object.json 的 size[2]，下降量=size_z*0.5，硬上限5.5mm。
当前木块 size_z≈11mm，目标 z≈0.011353m。

危险边界：当前已经很低。脚本只执行这一次，禁止超过半高；
ID1不发送；不闭合；不回home；动作后停止人工检查。
"""
import base64
import json
import os
import re
import subprocess
import time
from pathlib import Path

REMOTE = "/tmp/move_candidate0_last_half_height.py"
LOG = Path(__file__).resolve().parent / "move_candidate0_last_half_height.log"
OBJECT_METADATA = "/home/ubuntu/gpd/gpd_screenshots/object.json"
PITCH = 40.0
ID2 = 534
EXPECTED = {6: 547, 5: 367, 4: 877, 3: 468, 2: 534}
HALF_FACTOR = 0.5
MAX_DESCENT_M = 0.0055
DURATION = 5.0

if os.environ.get("LAST_HALF_HEIGHT_INNER") != "1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET

    payload = base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    remote = (
        "docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
        "'export ROS_DOMAIN_ID=100; export need_compile=False; "
        "export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
        "source /opt/ros/humble/setup.zsh; "
        "source /home/ubuntu/ros2_ws/install/setup.zsh; "
        f"printf %s {payload} | base64 -d > {REMOTE}; "
        f"LAST_HALF_HEIGHT_INNER=1 python3 {REMOTE}'"
    )
    env = os.environ.copy()
    env["SSHPASS"] = ARM_SSH_PASSWORD
    command = [
        "sshpass", "-e", "ssh", "-o", "StrictHostKeyChecking=no",
        "-o", "ConnectTimeout=10", ROBOT_SSH_TARGET, remote,
    ]
    print(f"连接 {ROBOT_SSH_TARGET} / ArmPiUltra", flush=True)
    print("最后一次最多下降物体半高5.5mm；不闭合、不回home。", flush=True)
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


def read_descent():
    with open(OBJECT_METADATA, encoding="utf-8") as stream:
        metadata = json.load(stream)
    size = metadata.get("size")
    if not isinstance(size, list) or len(size) != 3:
        raise RuntimeError(f"metadata.size无效：{size!r}")
    height = float(size[2])
    if not 0.001 <= height <= 0.080:
        raise RuntimeError(f"metadata.size[2]异常：{height:.6f}m")
    descent = height * HALF_FACTOR
    if descent > MAX_DESCENT_M + 1e-9:
        raise RuntimeError(
            f"半高下降量={descent * 1000:.2f}mm，超过硬上限5.50mm；拒绝动作"
        )
    return metadata, descent


def call_ik(target):
    request = (
        "{position: [%0.8f, %0.8f, %0.8f], pitch: %0.8f, "
        "pitch_range: [%0.8f, %0.8f], resolution: 0.5, duration: 5.0}"
        % (*target, PITCH, PITCH, PITCH)
    )
    result = subprocess.run(
        [
            "timeout", "20", "ros2", "service", "call",
            "/kinematics/set_pose_target",
            "kinematics_msgs/srv/SetRobotPose", request,
        ],
        capture_output=True,
        text=True,
    )
    output = result.stdout + "\n" + result.stderr
    match = re.search(r"pulse=\[([^\]]*)\].*?rpy=\[([^\]]*)\]", output, re.S)
    if result.returncode or not match:
        raise RuntimeError("严格IK失败：\n" + output[-2000:])
    pulse = [
        int(float(value.strip()))
        for value in match.group(1).split(",")
        if value.strip()
    ]
    rpy = [
        float(value.strip())
        for value in match.group(2).split(",")
        if value.strip()
    ]
    if len(pulse) != 5 or len(rpy) < 2 or abs(rpy[1] - PITCH) > 1:
        raise RuntimeError(f"严格IK检查失败 pulse={pulse} rpy={rpy}")
    pulse[4] = ID2
    return pulse, rpy


def main():
    metadata, descent = read_descent()
    rclpy.init()
    node = rclpy.create_node("move_candidate0_last_half_height")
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
        print("等待完整servo_states反馈，最多12秒；未收到则不动作。", flush=True)
        deadline = time.time() + 12
        while time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            if all(states.get(sid) is not None for sid in (1, 2, 3, 4, 5, 6)):
                break
        actual = {sid: states.get(sid) for sid in (6, 5, 4, 3, 2, 1)}
        print("metadata size(m):", metadata.get("size"), flush=True)
        print(f"受限下降量=size_z*0.5={descent * 1000:.2f}mm；硬上限5.50mm", flush=True)
        print("动作前反馈:", actual, flush=True)
        if not all(actual.get(sid) is not None for sid in EXPECTED):
            raise RuntimeError(f"servo_states反馈不完整：{actual}；拒绝最后下降")
        for sid, expected in EXPECTED.items():
            if abs(actual[sid] - expected) > 8:
                raise RuntimeError(
                    f"ID{sid}状态异常：实际={actual[sid]}，"
                    f"期望={expected}；拒绝最后下降"
                )

        pose = get_pose(node, pose_client)
        current = [pose.position.x, pose.position.y, pose.position.z]
        target = [current[0], current[1], current[2] - descent]
        print(
            f"动作前FK: x={current[0]:.6f} y={current[1]:.6f} z={current[2]:.6f}",
            flush=True,
        )
        print(
            f"动态目标: x={target[0]:.6f} y={target[1]:.6f} z={target[2]:.6f}",
            flush=True,
        )
        pulse, rpy = call_ik(target)
        print("严格IK rpy:", rpy, "发送pulse:", pulse, flush=True)

        deadline = time.time() + 10
        while publisher.get_subscription_count() < 1 and time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if publisher.get_subscription_count() < 1:
            raise RuntimeError("/servo_controller无订阅者")

        message = ServosPosition()
        message.duration = DURATION
        message.position_unit = "pulse"
        for sid, value in zip((6, 5, 4, 3, 2), pulse):
            item = ServoPosition()
            item.id = sid
            item.position = float(value)
            message.position.append(item)
        publisher.publish(message)
        rclpy.spin_once(node, timeout_sec=0.5)
        print("最后半高下降已发送；ID1未发送", flush=True)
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
        print("保持当前位置；不闭合、不回home。", flush=True)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
