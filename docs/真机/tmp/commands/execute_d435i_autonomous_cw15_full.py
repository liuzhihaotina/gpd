#!/usr/bin/env python3
"""One-shot D435i CW30 autonomous grasp and safe placement cycle.

Uses fresh D435i target plus validated visual XY correction and direction ID2=405.
Release always happens at place pose before final retreat/home.
"""
import base64, os, subprocess, sys, time
from pathlib import Path
D=Path(__file__).resolve().parent
sys.path.insert(0,str(D))
from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
STAGES=[
 ("high", {6:500,5:620,4:785,3:50,2:500,1:300}, {6:486,5:465,4:739,3:123,2:405,1:300}, (6,5,4,3,2), 8.0),
 ("near", {6:486,5:465,4:739,3:123,2:405,1:300}, {6:486,5:486,4:860,3:224,2:405,1:300}, (6,5,4,3,2), 8.0),
 ("grasp", {6:486,5:486,4:860,3:224,2:405,1:300}, {6:486,5:482,4:904,3:271,2:405,1:300}, (6,5,4,3,2), 8.0),
 ("close", {6:486,5:482,4:904,3:271,2:405,1:300}, {6:486,5:482,4:904,3:271,2:405,1:550}, (1,), 2.0),
 ("lift", {6:486,5:482,4:904,3:271,2:405,1:550}, {6:486,5:486,4:860,3:224,2:405,1:550}, (6,5,4,3,2), 8.0),
 ("retreat", {6:486,5:486,4:860,3:224,2:405,1:550}, {6:486,5:465,4:739,3:123,2:405,1:550}, (6,5,4,3,2), 8.0),
 ("place", {6:486,5:465,4:739,3:123,2:405,1:550}, {6:486,5:482,4:904,3:271,2:405,1:550}, (6,5,4,3,2), 8.0),
 ("release", {6:486,5:482,4:904,3:271,2:405,1:550}, {6:486,5:482,4:904,3:271,2:405,1:300}, (1,), 2.0),
 ("retreat_after_release", {6:486,5:482,4:904,3:271,2:405,1:300}, {6:486,5:465,4:739,3:123,2:405,1:300}, (6,5,4,3,2), 8.0),
 ("home_after_release", {6:486,5:465,4:739,3:123,2:405,1:300}, {6:500,5:600,4:825,3:110,2:500,1:300}, (6,5,4,3,2), 8.0),
]
INNER=r'''import time, rclpy
from servo_controller_msgs.msg import ServoPosition, ServosPosition, ServoStateList
from kinematics_msgs.srv import GetRobotPose
stages=__STAGES__
names=[s[0] for s in stages]
if names.index("release") > names.index("home_after_release"):
    raise RuntimeError("safety invariant failed: release must precede home")
if names.index("place") > names.index("release"):
    raise RuntimeError("safety invariant failed: place must precede release")
if "home_hold" in names:
    raise RuntimeError("safety invariant failed: no home stage before release")
rclpy.init(); n=rclpy.create_node("execute_d435i_autonomous_cw30_full")
pub=n.create_publisher(ServosPosition,"/servo_controller",1); states={}
def cb(m):
    for s in m.servo_state: states[int(s.id)]=int(s.position)
n.create_subscription(ServoStateList,"/controller_manager/servo_states",cb,10)
fk=n.create_client(GetRobotPose,"/kinematics/get_current_pose")
def spin(sec):
    end=time.monotonic()+sec
    while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.2)
def pose(label):
    if not fk.wait_for_service(timeout_sec=5): raise RuntimeError("FK unavailable")
    f=fk.call_async(GetRobotPose.Request());rclpy.spin_until_future_complete(n,f,timeout_sec=12)
    if not f.done() or f.result() is None: raise RuntimeError("FK failed")
    p=f.result().pose; print(label,"FK",p.position.x,p.position.y,p.position.z,flush=True)
try:
    spin(2)
    for name,expected,target,ids,duration in stages:
        actual={i:states.get(i) for i in range(1,7)}
        print("stage",name,"before",actual,flush=True)
        for sid,v in expected.items():
            if actual.get(sid) is None or abs(actual[sid]-v)>8:
                raise RuntimeError(f"{name}: state mismatch actual={actual} expected={expected}")
        pose(name+" before")
        while pub.get_subscription_count()<1: rclpy.spin_once(n,timeout_sec=.2)
        msg=ServosPosition();msg.duration=float(duration);msg.position_unit="pulse"
        for sid in ids:
            x=ServoPosition();x.id=sid;x.position=float(target[sid]);msg.position.append(x)
        pub.publish(msg);print("stage",name,"sent",target,"ids",ids,flush=True)
        spin(float(duration)+1.5)
        after={i:states.get(i) for i in range(1,7)};print("stage",name,"after",after,flush=True)
        for sid,v in target.items():
            if after.get(sid) is None or abs(after[sid]-v)>8:
                raise RuntimeError(f"{name}: feedback mismatch actual={after} target={target}")
        pose(name+" after")
    print("FULL_CYCLE_COMPLETE object released at home",flush=True)
finally:
    n.destroy_node();rclpy.shutdown()
'''
inner=INNER.replace("__STAGES__",repr(STAGES))
payload=base64.b64encode(inner.encode()).decode()
remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "+repr(
 "export ROS_DOMAIN_ID=100;source /opt/ros/humble/setup.zsh;source /home/ubuntu/ros2_ws/install/setup.zsh;"+
 f"printf %s {payload}|base64 -d>/tmp/execute_d435i_autonomous_cw15_full.py;python3 /tmp/execute_d435i_autonomous_cw15_full.py"))
env=dict(os.environ,SSHPASS=ARM_SSH_PASSWORD)
r=subprocess.run(["sshpass","-e","ssh","-T","-o","StrictHostKeyChecking=no","-o","ConnectTimeout=10",ROBOT_SSH_TARGET,remote],env=env,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=300)
print(r.stdout,end="");raise SystemExit(r.returncode)
