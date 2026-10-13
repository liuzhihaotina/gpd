#!/usr/bin/env python3
"""单步 TCP 水平验证：开发机入口，执行前请操作者确认现场安全。

目标：从当前姿态沿基座 +X 移动 69mm，保持当前 Y/Z，严格 pitch=50°。
只控制舵机 ID 2~6；绝不控制夹爪 ID 1；不下降、不闭合、不自动回 home。
"""

import base64
import os
import subprocess
import sys
from pathlib import Path

LOG = Path(__file__).resolve().parent / "tcp_forward_69mm_step.log"

if os.environ.get("TCP_STEP_INNER") != "1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET

    source = Path(__file__).read_bytes()
    payload = base64.b64encode(source).decode("ascii")
    remote_script = "/tmp/tcp_forward_69mm_step.py"
    remote = (
        "docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
        "'export ROS_DOMAIN_ID=100; export need_compile=False; "
        "export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
        "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
        f"printf %s {payload} | base64 -d > {remote_script}; "
        f"TCP_STEP_INNER=1 python3 {remote_script}'"
    )
    env = os.environ.copy()
    env["SSHPASS"] = ARM_SSH_PASSWORD
    cmd = [
        "sshpass", "-e", "ssh", "-tt", "-o", "StrictHostKeyChecking=no",
        "-o", "ConnectTimeout=10", ROBOT_SSH_TARGET, remote,
    ]
    print(f"连接 {ROBOT_SSH_TARGET} / ArmPiUltra", flush=True)
    print("警告：脚本将真实移动机械臂；执行前由操作者自行确认现场安全。", flush=True)
    with LOG.open("w", encoding="utf-8") as log:
        proc = subprocess.Popen(cmd, env=env, stdin=None, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, text=True, bufsize=1)
        assert proc.stdout is not None
        for line in proc.stdout:
            print(line, end="", flush=True)
            log.write(line)
            log.flush()
        rc = proc.wait()
    print(f"日志：{LOG}")
    raise SystemExit(rc)

# ======================== container-side single step ========================
import math
import time

import rclpy
from kinematics_msgs.srv import GetRobotPose, SetRobotPose
from servo_controller_msgs.msg import ServosPosition, ServoPosition

MOVE_X = 0.069
EXPECTED_START = [0.1311233567, 0.0, 0.1016408255]
ABSOLUTE_TARGET = [0.2001233567, 0.0, 0.1016408255]
TARGET_PITCH = 50.0


def call(node, client, request, timeout=10.0):
    if not client.wait_for_service(timeout_sec=5.0):
        raise RuntimeError(f"服务不可用：{client.srv_name}")
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        future.cancel()
        raise RuntimeError(f"服务响应超时：{client.srv_name}")
    result = future.result()
    if result is None:
        raise RuntimeError(f"服务返回空：{client.srv_name}")
    return result


def current_pose(node, client):
    return call(node, client, GetRobotPose.Request()).pose


def main():
    rclpy.init()
    node = rclpy.create_node("tcp_forward_69mm_single_step")
    get_pose = node.create_client(GetRobotPose, "/kinematics/get_current_pose")
    set_pose = node.create_client(SetRobotPose, "/kinematics/set_pose_target")
    publisher = node.create_publisher(ServosPosition, "/servo_controller", 1)
    try:
        pose = current_pose(node, get_pose)
        start = [pose.position.x, pose.position.y, pose.position.z]
        target = ABSOLUTE_TARGET.copy()
        start_error = math.sqrt(sum((start[i] - EXPECTED_START[i]) ** 2 for i in range(3)))
        target_error = math.sqrt(sum((start[i] - target[i]) ** 2 for i in range(3)))
        print("\n=== 当前状态 ===", flush=True)
        print(f"当前 FK: x={start[0]:.6f} y={start[1]:.6f} z={start[2]:.6f}", flush=True)
        print(f"绝对目标: x={target[0]:.6f} y={target[1]:.6f} z={target[2]:.6f}", flush=True)
        print(f"实验定义: 从已知home沿+X {MOVE_X*1000:.1f}mm；pitch={TARGET_PITCH:.1f}°", flush=True)

        if target_error < 0.003:
            print("当前已在本次绝对目标附近；拒绝重复动作。", flush=True)
            return 0
        if start_error > 0.010:
            raise RuntimeError("当前不在实验起点home附近；拒绝把相对位移重复累加")

        if not (0.10 <= target[0] <= 0.24 and abs(target[1]) <= 0.08 and 0.09 <= target[2] <= 0.16):
            raise RuntimeError("目标超出本次保守标定范围，拒绝动作")

        req = SetRobotPose.Request()
        req.position = [float(v) for v in target]
        req.pitch = TARGET_PITCH
        req.pitch_range = [TARGET_PITCH, TARGET_PITCH]
        req.resolution = 0.5
        req.duration = 5.0
        response = call(node, set_pose, req)
        pulse = [int(v) for v in response.pulse]
        rpy = list(response.rpy)
        print(f"IK pulse (ID6,5,4,3,2): {pulse}", flush=True)
        print(f"IK rpy: {rpy}", flush=True)
        if len(pulse) != 5:
            raise RuntimeError("IK无解，拒绝动作")
        if len(rpy) < 2 or abs(float(rpy[1]) - TARGET_PITCH) > 1.0:
            raise RuntimeError("IK实际pitch不符，拒绝动作")
        if any(v < 100 or v > 900 for v in pulse):
            raise RuntimeError("存在接近舵机极限的pulse，拒绝动作")

        print("\n动作内容：只移动 ID6~2；持续5秒；ID1夹爪完全不发送。", flush=True)
        print("确认纸张固定、工作区无木块/障碍、急停可用。", flush=True)
        print("安全检查通过，开始单步动作。", flush=True)

        msg = ServosPosition()
        msg.duration = 5.0
        msg.position_unit = "pulse"
        for servo_id, value in zip((6, 5, 4, 3, 2), pulse):
            item = ServoPosition()
            item.id = servo_id
            item.position = float(value)
            msg.position.append(item)
        publisher.publish(msg)
        print("已发送单步移动，等待完成……", flush=True)
        time.sleep(6.0)

        final_pose = current_pose(node, get_pose)
        final = [final_pose.position.x, final_pose.position.y, final_pose.position.z]
        error = [final[i] - target[i] for i in range(3)]
        print("\n=== 动作后只读检查 ===", flush=True)
        print(f"实际 FK: x={final[0]:.6f} y={final[1]:.6f} z={final[2]:.6f}", flush=True)
        print(f"FK误差: dx={error[0]*1000:+.1f} dy={error[1]*1000:+.1f} dz={error[2]*1000:+.1f}mm", flush=True)
        print("机械臂保持在标定点。不要移动纸张。", flush=True)
        print("请测量：指尖中点相对十字前后/左右偏差，以及最低点到纸面距离。", flush=True)
        print("脚本未闭合夹爪，未下降，未自动回home。", flush=True)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
