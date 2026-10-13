#!/usr/bin/env python3
"""开发机入口：单次测试 ID2 腕部旋转方向。

用法：
  python3 test_id2_yaw_step.py 480
  python3 test_id2_yaw_step.py 500
  python3 test_id2_yaw_step.py 520

每次只执行一个 ID2 pulse。
ID6/5/4/3 固定 home；ID1 夹爪不发送、不闭合。
脚本不自动循环，便于每次动作后人工观察夹爪方向。
"""

import base64
import os
import subprocess
import sys
import time
from pathlib import Path

if len(sys.argv) != 2:
    raise SystemExit("用法：python3 test_id2_yaw_step.py 480|500|520")
try:
    requested_id2 = int(sys.argv[1])
except ValueError:
    raise SystemExit("ID2 pulse 必须是整数")
if not 350 <= requested_id2 <= 650:
    raise SystemExit("ID2 pulse 超出本次保守测试范围 350~650")

REMOTE = "/tmp/test_id2_yaw_step.py"
LOG = Path(__file__).resolve().parent / f"test_id2_yaw_{requested_id2}.log"

if os.environ.get("ID2_YAW_INNER") != "1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET

    payload = base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    remote = (
        "docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
        "'export ROS_DOMAIN_ID=100; export need_compile=False; "
        "export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
        "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
        f"printf %s {payload} | base64 -d > {REMOTE}; "
        f"ID2_YAW_INNER=1 python3 {REMOTE} {requested_id2}'"
    )
    env = os.environ.copy()
    env["SSHPASS"] = ARM_SSH_PASSWORD
    cmd = [
        "sshpass", "-e", "ssh", "-o", "StrictHostKeyChecking=no",
        "-o", "ConnectTimeout=10", ROBOT_SSH_TARGET, remote,
    ]
    print(f"连接 {ROBOT_SSH_TARGET} / ArmPiUltra", flush=True)
    print(f"测试 ID2 pulse={requested_id2}；只执行本次，不自动循环。", flush=True)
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

# ======================== container-side one-step test ========================
import rclpy
from kinematics_msgs.srv import GetRobotPose
from servo_controller_msgs.msg import ServoPosition, ServosPosition, ServoStateList

HOME = {6: 500, 5: 600, 4: 825, 3: 110}
DURATION = 3.0


def call_pose(node, client):
    if not client.wait_for_service(timeout_sec=5.0):
        raise RuntimeError("/kinematics/get_current_pose 不可用")
    future = client.call_async(client.srv_type.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=12.0)
    if not future.done() or future.result() is None:
        raise RuntimeError("get_current_pose 超时")
    return future.result().pose


def main():
    rclpy.init()
    node = rclpy.create_node("test_id2_yaw_one_step")
    pose_client = node.create_client(GetRobotPose, "/kinematics/get_current_pose")
    pub = node.create_publisher(ServosPosition, "/servo_controller", 1)
    states = {}

    def state_callback(msg):
        for item in msg.servo_state:
            states[int(item.id)] = int(item.position)

    node.create_subscription(ServoStateList, "/controller_manager/servo_states",
                             state_callback, 1)
    try:
        # Let state subscription receive current positions.
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.2)
        print("当前舵机反馈：", {i: states.get(i) for i in (6, 5, 4, 3, 2, 1)}, flush=True)
        for sid, home in HOME.items():
            actual = states.get(sid)
            if actual is not None and abs(actual - home) > 25:
                raise RuntimeError(
                    f"ID{sid} 不在 home 附近：实际={actual}，期望={home}；拒绝 ID2 测试"
                )

        pose = call_pose(node, pose_client)
        print(f"动作前 FK: x={pose.position.x:.6f} y={pose.position.y:.6f} z={pose.position.z:.6f}", flush=True)
        print("动作内容：ID6=500, ID5=600, ID4=825, ID3=110, ID2=%d" % requested_id2, flush=True)
        print("ID1 不发送；夹爪不闭合。", flush=True)

        deadline = time.time() + 10.0
        while pub.get_subscription_count() < 1 and time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if pub.get_subscription_count() < 1:
            raise RuntimeError("/servo_controller 无订阅者，拒绝发布")

        message = ServosPosition()
        message.duration = DURATION
        message.position_unit = "pulse"
        for sid, value in ((6, 500), (5, 600), (4, 825), (3, 110), (2, requested_id2)):
            item = ServoPosition()
            item.id = sid
            item.position = float(value)
            message.position.append(item)
        pub.publish(message)
        rclpy.spin_once(node, timeout_sec=0.5)
        print("动作已发送，等待反馈。", flush=True)
        time.sleep(DURATION + 1.0)
        for _ in range(5):
            rclpy.spin_once(node, timeout_sec=0.2)
        print("动作后舵机反馈：", {i: states.get(i) for i in (6, 5, 4, 3, 2, 1)}, flush=True)
        pose = call_pose(node, pose_client)
        print(f"动作后 FK: x={pose.position.x:.6f} y={pose.position.y:.6f} z={pose.position.z:.6f}", flush=True)
        print("请从上方观察夹爪开口方向，记录顺时针/逆时针和相对角度。", flush=True)
        print("本脚本不会自动恢复 ID2=500；需要时另执行 test_id2_yaw_step.py 500。", flush=True)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
