#!/usr/bin/env python3
"""开发机入口：低速前移剩余约6mm TCP验证。

当前已知起点：动作后 FK≈[0.219832, 0, 0.100829]
绝对目标： [0.225832, 0, 0.100829]
只发送 ID6~ID2；不发送 ID1；不回 home。
"""

import base64
import os
import subprocess
import sys
import time
from pathlib import Path

REMOTE = "/tmp/tcp_forward_6mm_step.py"
LOG = Path(__file__).resolve().parent / "tcp_forward_6mm_step.log"

if os.environ.get("TCP6_INNER") != "1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET

    source = Path(__file__).read_bytes()
    payload = base64.b64encode(source).decode("ascii")
    remote_cmd = (
        "docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
        "'export ROS_DOMAIN_ID=100; export need_compile=False; "
        "export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
        "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
        f"printf %s {payload} | base64 -d > {REMOTE}; "
        f"TCP6_INNER=1 python3 {REMOTE}'"
    )
    env = os.environ.copy()
    env["SSHPASS"] = ARM_SSH_PASSWORD
    cmd = [
        "sshpass", "-e", "ssh", "-o", "StrictHostKeyChecking=no",
        "-o", "ConnectTimeout=10", ROBOT_SSH_TARGET, remote_cmd,
    ]
    print(f"连接 {ROBOT_SSH_TARGET} / ArmPiUltra", flush=True)
    print("警告：脚本会真实前移约6mm；确认前方无障碍、急停可用。", flush=True)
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

import rclpy
from kinematics_msgs.srv import GetRobotPose, SetRobotPose
from servo_controller_msgs.msg import ServoPosition, ServosPosition, ServoStateList

START = [0.219832, 0.0, 0.100829]
TARGET = [0.225832, 0.0, 0.100829]
PITCH = 50.0
DURATION = 5.0


def call(node, client, request, timeout=12.0):
    if not client.wait_for_service(timeout_sec=5.0):
        raise RuntimeError(f"service unavailable: {client.srv_name}")
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        future.cancel()
        raise RuntimeError(f"service timeout: {client.srv_name}")
    result = future.result()
    if result is None:
        raise RuntimeError(f"empty response: {client.srv_name}")
    return result


def main():
    rclpy.init()
    node = rclpy.create_node("tcp_forward_6mm_single_step")
    fk_client = node.create_client(GetRobotPose, "/kinematics/get_current_pose")
    ik_client = node.create_client(SetRobotPose, "/kinematics/set_pose_target")
    pub = node.create_publisher(ServosPosition, "/servo_controller", 1)
    states = {}

    def on_states(msg):
        for item in msg.servo_state:
            states[int(item.id)] = int(item.position)

    node.create_subscription(ServoStateList, "/controller_manager/servo_states", on_states, 1)
    try:
        pose = call(node, fk_client, GetRobotPose.Request()).pose
        current = [pose.position.x, pose.position.y, pose.position.z]
        start_error = sum((current[i] - START[i]) ** 2 for i in range(3)) ** 0.5
        target_error = sum((current[i] - TARGET[i]) ** 2 for i in range(3)) ** 0.5
        print("=== 当前状态 ===", flush=True)
        print("当前 FK: x=%.6f y=%.6f z=%.6f" % tuple(current), flush=True)
        print("绝对目标: x=%.6f y=%.6f z=%.6f" % tuple(TARGET), flush=True)
        print("动作：沿基座+X前移6.0mm；Y/Z保持；pitch=50.0°", flush=True)
        if target_error < 0.002:
            print("已经接近绝对目标，拒绝重复动作。", flush=True)
            return 0
        if start_error > 0.006:
            raise RuntimeError("当前不在预期起点附近，拒绝重复累加")

        req = SetRobotPose.Request()
        req.position = TARGET
        req.pitch = PITCH
        req.pitch_range = [PITCH, PITCH]
        req.resolution = 0.5
        req.duration = DURATION
        response = call(node, ik_client, req)
        pulse = [int(v) for v in response.pulse]
        rpy = list(response.rpy)
        print("IK pulse (ID6,5,4,3,2):", pulse, flush=True)
        print("IK rpy:", rpy, flush=True)
        if len(pulse) != 5:
            raise RuntimeError("IK无解，拒绝动作")
        if len(rpy) < 2 or abs(float(rpy[1]) - PITCH) > 1.0:
            raise RuntimeError("实际pitch不符合50°，拒绝动作")
        if any(v < 100 or v > 900 for v in pulse):
            raise RuntimeError("pulse接近舵机极限，拒绝动作")

        deadline = time.time() + 10.0
        while pub.get_subscription_count() < 1 and time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        count = pub.get_subscription_count()
        print(f"/servo_controller订阅者数量: {count}", flush=True)
        if count < 1:
            raise RuntimeError("/servo_controller没有订阅者，拒绝发布")

        msg = ServosPosition()
        msg.duration = DURATION
        msg.position_unit = "pulse"
        for servo_id, value in zip((6, 5, 4, 3, 2), pulse):
            item = ServoPosition()
            item.id = servo_id
            item.position = float(value)
            msg.position.append(item)
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.5)
        print("动作消息已发送，等待反馈……", flush=True)
        time.sleep(DURATION + 1.0)
        for _ in range(5):
            rclpy.spin_once(node, timeout_sec=0.2)
        print("舵机反馈:", {k: states.get(k) for k in (6, 5, 4, 3, 2)}, flush=True)

        final_pose = call(node, fk_client, GetRobotPose.Request()).pose
        final = [final_pose.position.x, final_pose.position.y, final_pose.position.z]
        error = [(final[i] - TARGET[i]) * 1000.0 for i in range(3)]
        print("=== 动作后 ===", flush=True)
        print("实际 FK: x=%.6f y=%.6f z=%.6f" % tuple(final), flush=True)
        print("FK误差: dx=%+.1f dy=%+.1f dz=%+.1fmm" % tuple(error), flush=True)
        print("保持当前位置，不回home，不闭合夹爪。", flush=True)
        print("请重新测量指尖中点相对十字的前后/左右距离。", flush=True)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
