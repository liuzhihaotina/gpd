#!/usr/bin/env python3
"""开发机入口：机械臂低速回标准 home；不控制夹爪 ID1。"""
import base64
import os
import subprocess
import sys
import time
from pathlib import Path

REMOTE="/tmp/return_home_safe.py"
LOG=Path(__file__).resolve().parent/"return_home_safe.log"

if os.environ.get("RETURN_HOME_INNER") != "1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET

    payload=base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
            "'export ROS_DOMAIN_ID=100; export need_compile=False; export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
            "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
            f"printf %s {payload} | base64 -d > {REMOTE}; RETURN_HOME_INNER=1 python3 {REMOTE}'")
    env=os.environ.copy(); env["SSHPASS"]=ARM_SSH_PASSWORD
    cmd=["sshpass","-e","ssh","-o","StrictHostKeyChecking=no","-o","ConnectTimeout=10",ROBOT_SSH_TARGET,remote]
    print(f"连接 {ROBOT_SSH_TARGET} / ArmPiUltra；准备低速回home",flush=True)
    lines=[]
    with subprocess.Popen(cmd,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1) as p:
        assert p.stdout is not None
        for line in p.stdout:
            print(line,end="",flush=True); lines.append(line)
        rc=p.wait()
    LOG.write_text("".join(lines),encoding="utf-8")
    print(f"日志：{LOG}"); raise SystemExit(rc)

import rclpy
from kinematics_msgs.srv import GetRobotPose
from servo_controller_msgs.msg import ServoPosition, ServosPosition, ServoStateList

HOME={6:500,5:600,4:825,3:110,2:500}
DURATION=5.0

def call(node,client,req,timeout=12):
    if not client.wait_for_service(timeout_sec=5): raise RuntimeError(f"service unavailable: {client.srv_name}")
    f=client.call_async(req); rclpy.spin_until_future_complete(node,f,timeout_sec=timeout)
    if not f.done(): f.cancel(); raise RuntimeError(f"service timeout: {client.srv_name}")
    if f.result() is None: raise RuntimeError("empty service response")
    return f.result()

def main():
    rclpy.init(); node=rclpy.create_node("return_home_safe_single_step")
    fk=node.create_client(GetRobotPose,"/kinematics/get_current_pose")
    pub=node.create_publisher(ServosPosition,"/servo_controller",1)
    states={}
    def cb(msg):
        for s in msg.servo_state: states[int(s.id)]=int(s.position)
    node.create_subscription(ServoStateList,"/controller_manager/servo_states",cb,1)
    try:
        pose=call(node,fk,GetRobotPose.Request()).pose
        print(f"动作前FK: [{pose.position.x:.6f}, {pose.position.y:.6f}, {pose.position.z:.6f}]",flush=True)
        deadline=time.time()+10
        while pub.get_subscription_count()<1 and time.time()<deadline: rclpy.spin_once(node,timeout_sec=.2)
        if pub.get_subscription_count()<1: raise RuntimeError("/servo_controller无订阅者")
        msg=ServosPosition(); msg.duration=DURATION; msg.position_unit="pulse"
        for sid in (6,5,4,3,2):
            item=ServoPosition(); item.id=sid; item.position=float(HOME[sid]); msg.position.append(item)
        print(f"回home pulse={HOME}；ID1不发送",flush=True)
        pub.publish(msg); rclpy.spin_once(node,timeout_sec=.5); time.sleep(DURATION+1)
        for _ in range(5): rclpy.spin_once(node,timeout_sec=.2)
        print("舵机反馈:",{k:states.get(k) for k in (6,5,4,3,2,1)},flush=True)
        pose=call(node,fk,GetRobotPose.Request()).pose
        print(f"动作后FK: [{pose.position.x:.6f}, {pose.position.y:.6f}, {pose.position.z:.6f}]",flush=True)
        print("已回home；夹爪ID1保持原位置。",flush=True)
        return 0
    finally: node.destroy_node(); rclpy.shutdown()

if __name__=="__main__": raise SystemExit(main())
