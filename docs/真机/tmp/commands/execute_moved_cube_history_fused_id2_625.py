#!/usr/bin/env python3
"""Execute latest historical-frame fused cube grasp and safe placement.

Target comes from complete observation at ID6..ID2=[500,620,785,50,500].
Current high-view occlusion is expected and is not used to re-estimate target.
Release occurs at place pose before retreat/home.
"""
import base64, os, subprocess, sys, time
from pathlib import Path
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET

STAGES = [
    ("high", {6:500,5:620,4:785,3:50,2:500,1:300},
             {6:447,5:439,4:706,3:117,2:625,1:300}, (6,5,4,3,2), 9.0),
    ("near", {6:447,5:439,4:706,3:117,2:625,1:300},
             {6:447,5:463,4:834,3:221,2:625,1:300}, (6,5,4,3,2), 9.0),
    ("grasp", {6:447,5:463,4:834,3:221,2:625,1:300},
              {6:447,5:459,4:878,3:268,2:625,1:300}, (6,5,4,3,2), 9.0),
    ("close", {6:447,5:459,4:878,3:268,2:625,1:300},
              {6:447,5:459,4:878,3:268,2:625,1:550}, (1,), 2.0),
    ("lift", {6:447,5:459,4:878,3:268,2:625,1:550},
             {6:447,5:463,4:834,3:221,2:625,1:550}, (6,5,4,3,2), 9.0),
    ("retreat", {6:447,5:463,4:834,3:221,2:625,1:550},
                {6:447,5:439,4:706,3:117,2:625,1:550}, (6,5,4,3,2), 9.0),
    ("place", {6:447,5:439,4:706,3:117,2:625,1:550},
              {6:447,5:459,4:878,3:268,2:625,1:550}, (6,5,4,3,2), 9.0),
    ("release", {6:447,5:459,4:878,3:268,2:625,1:550},
                {6:447,5:459,4:878,3:268,2:625,1:300}, (1,), 2.0),
    ("retreat_after_release", {6:447,5:459,4:878,3:268,2:625,1:300},
                               {6:447,5:439,4:706,3:117,2:625,1:300}, (6,5,4,3,2), 9.0),
    ("home_after_release", {6:447,5:439,4:706,3:117,2:625,1:300},
                            {6:500,5:600,4:825,3:110,2:500,1:300}, (6,5,4,3,2), 9.0),
]

INNER = r'''import time, rclpy
from servo_controller_msgs.msg import ServoPosition, ServosPosition, ServoStateList
from kinematics_msgs.srv import GetRobotPose
stages = __STAGES__
names = [item[0] for item in stages]
if names.index("place") > names.index("release"):
    raise RuntimeError("safety invariant failed: place must precede release")
if names.index("release") > names.index("home_after_release"):
    raise RuntimeError("safety invariant failed: release must precede home")
if "home_hold" in names:
    raise RuntimeError("safety invariant failed: home before release forbidden")
rclpy.init()
node = rclpy.create_node("execute_moved_cube_history_fused_id2_625")
pub = node.create_publisher(ServosPosition, "/servo_controller", 1)
states = {}
def state_cb(message):
    for item in message.servo_state:
        states[int(item.id)] = int(item.position)
node.create_subscription(ServoStateList, "/controller_manager/servo_states", state_cb, 10)
fk = node.create_client(GetRobotPose, "/kinematics/get_current_pose")
def spin(seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
def print_fk(label):
    if not fk.wait_for_service(timeout_sec=5):
        raise RuntimeError("FK service unavailable")
    future = fk.call_async(GetRobotPose.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=12)
    if not future.done() or future.result() is None:
        raise RuntimeError("FK request failed")
    pose = future.result().pose
    print(label, "FK", pose.position.x, pose.position.y, pose.position.z, flush=True)
try:
    spin(3)
    for name, expected, target, command_ids, duration in stages:
        actual = {sid: states.get(sid) for sid in range(1, 7)}
        print("stage", name, "before", actual, flush=True)
        for sid, value in expected.items():
            if actual.get(sid) is None or abs(actual[sid] - value) > 8:
                raise RuntimeError(f"{name}: state mismatch actual={actual} expected={expected}")
        print_fk(name + " before")
        while pub.get_subscription_count() < 1:
            rclpy.spin_once(node, timeout_sec=0.2)
        message = ServosPosition()
        message.duration = float(duration)
        message.position_unit = "pulse"
        for sid in command_ids:
            item = ServoPosition()
            item.id = sid
            item.position = float(target[sid])
            message.position.append(item)
        pub.publish(message)
        print("stage", name, "sent", target, "ids", command_ids, flush=True)
        spin(float(duration) + 1.5)
        after = {sid: states.get(sid) for sid in range(1, 7)}
        print("stage", name, "after", after, flush=True)
        for sid, value in target.items():
            if after.get(sid) is None or abs(after[sid] - value) > 8:
                raise RuntimeError(f"{name}: feedback mismatch actual={after} target={target}")
        print_fk(name + " after")
    print("MOVED_CUBE_HISTORY_FUSED_CYCLE_COMPLETE", flush=True)
finally:
    node.destroy_node()
    rclpy.shutdown()
'''
inner = INNER.replace("__STAGES__", repr(STAGES))
payload = base64.b64encode(inner.encode()).decode()
remote = (
    "docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
    + repr(
        "export ROS_DOMAIN_ID=100; "
        "source /opt/ros/humble/setup.zsh; "
        "source /home/ubuntu/ros2_ws/install/setup.zsh; "
        f"printf %s {payload}|base64 -d>/tmp/execute_moved_cube_history_fused_id2_625.py; "
        "python3 /tmp/execute_moved_cube_history_fused_id2_625.py"
    )
)
environment = dict(os.environ, SSHPASS=ARM_SSH_PASSWORD)
result = subprocess.run(
    ["sshpass", "-e", "ssh", "-T", "-o", "StrictHostKeyChecking=no",
     "-o", "ConnectTimeout=10", ROBOT_SSH_TARGET, remote],
    env=environment, text=True, stdout=subprocess.PIPE,
    stderr=subprocess.STDOUT, timeout=360,
)
print(result.stdout, end="")
raise SystemExit(result.returncode)
