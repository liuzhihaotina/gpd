#!/usr/bin/env python3
"""TCP标定：高位水平修正，向纸面左方移动10mm。

已验证 +Y 对应纸面左方。
当前预期：ID6~2=[540,396,685,247,559]，ID1=300。
当前FK约=[0.262331,0.044370,0.111494]。
目标名义FK=[0.262331,0.054370,0.111494]。

只发送ID6~ID2；ID1保持300；不下降；不闭合；不回home。
"""
import base64
import os
import re
import subprocess
import sys
import time
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))
REMOTE = "/tmp/tcp_calibration_left10.py"
LOG = SCRIPT_DIR / "tcp_calibration_left10.log"
EXPECTED = {6: 540, 5: 396, 4: 685, 3: 247, 2: 559}
EXPECTED_ID1 = 300
TARGET = [0.262331, 0.054370, 0.111494]
PITCH = 40.0
ID2 = 559
DURATION = 5.0

if os.environ.get("TCP_LEFT10_INNER") != "1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
    payload = base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    remote = (
        "docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
        "'export ROS_DOMAIN_ID=100; export need_compile=False; "
        "export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
        "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
        f"printf %s {payload} | base64 -d > {REMOTE}; "
        f"TCP_LEFT10_INNER=1 python3 {REMOTE}'"
    )
    env = os.environ.copy(); env["SSHPASS"] = ARM_SSH_PASSWORD
    command = ["sshpass", "-e", "ssh", "-o", "StrictHostKeyChecking=no",
               "-o", "ConnectTimeout=10", ROBOT_SSH_TARGET, remote]
    print(f"连接 {ROBOT_SSH_TARGET} / ArmPiUltra", flush=True)
    print("TCP标定：向纸面左方移动10mm；不下降、不闭合。", flush=True)
    lines = []
    with subprocess.Popen(command, env=env, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, text=True, bufsize=1) as proc:
        assert proc.stdout is not None
        for line in proc.stdout:
            print(line, end="", flush=True); lines.append(line)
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


def call_ik():
    request = ("{position: [%0.8f, %0.8f, %0.8f], pitch: %0.8f, "
               "pitch_range: [%0.8f, %0.8f], resolution: 0.5, duration: 5.0}"
               % (*TARGET, PITCH, PITCH, PITCH))
    result = subprocess.run(["timeout", "20", "ros2", "service", "call",
                             "/kinematics/set_pose_target",
                             "kinematics_msgs/srv/SetRobotPose", request],
                            capture_output=True, text=True)
    output = result.stdout + "\n" + result.stderr
    pm = re.search(r"pulse=\[([^\]]*)\]", output, re.S)
    rm = re.search(r"rpy=\[([^\]]*)\]", output, re.S)
    if result.returncode or not pm or not rm:
        raise RuntimeError("严格IK失败：\n" + output[-2000:])
    pulse = [int(float(v.strip())) for v in pm.group(1).split(",") if v.strip()]
    rpy = [float(v.strip()) for v in rm.group(1).split(",") if v.strip()]
    if len(pulse) != 5 or len(rpy) < 2 or abs(rpy[1] - PITCH) > 1:
        raise RuntimeError(f"严格IK检查失败 pulse={pulse} rpy={rpy}")
    pulse[4] = ID2
    return pulse, rpy


def main():
    rclpy.init(); node = rclpy.create_node("tcp_calibration_left10")
    pose_client = node.create_client(GetRobotPose, "/kinematics/get_current_pose")
    publisher = node.create_publisher(ServosPosition, "/servo_controller", 1)
    states = {}
    def callback(message):
        for item in message.servo_state:
            states[int(item.id)] = int(item.position)
    node.create_subscription(ServoStateList, "/controller_manager/servo_states", callback, 10)
    try:
        deadline = time.time() + 12
        while time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=.2)
            if all(states.get(sid) is not None for sid in range(1, 7)): break
        actual = {sid: states.get(sid) for sid in (6,5,4,3,2,1)}
        print("动作前反馈:", actual, flush=True)
        for sid, expected in EXPECTED.items():
            if actual.get(sid) is None or abs(actual[sid] - expected) > 8:
                raise RuntimeError(f"ID{sid}状态异常：实际={actual.get(sid)}，期望={expected}；拒绝左移")
        if actual.get(1) is None or abs(actual[1] - EXPECTED_ID1) > 8:
            raise RuntimeError(f"ID1当前={actual.get(1)}，期望300；拒绝左移")
        pose = get_pose(node, pose_client)
        print(f"动作前FK: x={pose.position.x:.6f} y={pose.position.y:.6f} z={pose.position.z:.6f}", flush=True)
        pulse, rpy = call_ik()
        print("严格IK rpy:", rpy, "发送pulse:", pulse, flush=True)
        deadline = time.time() + 10
        while publisher.get_subscription_count() < 1 and time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=.2)
        if publisher.get_subscription_count() < 1: raise RuntimeError("/servo_controller无订阅者")
        message = ServosPosition(); message.duration = DURATION; message.position_unit = "pulse"
        for sid, value in zip((6,5,4,3,2), pulse):
            item = ServoPosition(); item.id = sid; item.position = float(value); message.position.append(item)
        publisher.publish(message); rclpy.spin_once(node, timeout_sec=.5)
        print("左移10mm动作已发送；ID1保持300。", flush=True)
        time.sleep(DURATION + 1)
        for _ in range(5): rclpy.spin_once(node, timeout_sec=.2)
        print("动作后反馈:", {sid: states.get(sid) for sid in (6,5,4,3,2,1)}, flush=True)
        pose = get_pose(node, pose_client)
        print(f"动作后FK: x={pose.position.x:.6f} y={pose.position.y:.6f} z={pose.position.z:.6f}", flush=True)
        print("停止；请确认夹爪中心是否对准木块。", flush=True)
        return 0
    finally:
        node.destroy_node(); rclpy.shutdown()

if __name__ == "__main__":
    raise SystemExit(main())
