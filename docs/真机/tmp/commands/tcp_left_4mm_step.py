#!/usr/bin/env python3
"""开发机入口：向基座 +Y（纸面左）移动4mm，校正当前右偏。

当前实测：指尖前后≈0，向右≈4mm。
假设项目坐标约定：+Y=左，因此目标 y=+0.004m。
只发送ID6~ID2，不发送ID1；不回home、不闭合。
"""
import base64, os, subprocess, sys, time
from pathlib import Path

REMOTE="/tmp/tcp_left_4mm_step.py"
LOG=Path(__file__).resolve().parent/"tcp_left_4mm_step.log"

if os.environ.get("TCPY4_INNER") != "1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET

    payload=base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
            "'export ROS_DOMAIN_ID=100; export need_compile=False; export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
            "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
            f"printf %s {payload} | base64 -d > {REMOTE}; TCPY4_INNER=1 python3 {REMOTE}'")
    env=os.environ.copy(); env["SSHPASS"]=ARM_SSH_PASSWORD
    cmd=["sshpass","-e","ssh","-o","StrictHostKeyChecking=no","-o","ConnectTimeout=10",ROBOT_SSH_TARGET,remote]
    print(f"连接 {ROBOT_SSH_TARGET} / ArmPiUltra",flush=True)
    print("将基座+Y视为纸面左；若现场坐标方向不确定，先停止。",flush=True)
    lines=[]
    with subprocess.Popen(cmd,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1) as p:
        assert p.stdout is not None
        for line in p.stdout:
            print(line,end="",flush=True); lines.append(line)
        rc=p.wait()
    LOG.write_text("".join(lines),encoding="utf-8")
    print(f"日志：{LOG}"); raise SystemExit(rc)

import rclpy
from kinematics_msgs.srv import GetRobotPose, SetRobotPose
from servo_controller_msgs.msg import ServoPosition, ServosPosition, ServoStateList

START=[0.226059,0.0,0.101095]
TARGET=[0.226059,0.004,0.101095]
PITCH=50.0; DURATION=5.0

def call(node,client,req,timeout=12):
    if not client.wait_for_service(timeout_sec=5): raise RuntimeError(f"service unavailable: {client.srv_name}")
    f=client.call_async(req); rclpy.spin_until_future_complete(node,f,timeout_sec=timeout)
    if not f.done(): f.cancel(); raise RuntimeError(f"service timeout: {client.srv_name}")
    if f.result() is None: raise RuntimeError("empty service response")
    return f.result()

def main():
    rclpy.init(); node=rclpy.create_node("tcp_left_4mm_single_step")
    fk=node.create_client(GetRobotPose,"/kinematics/get_current_pose")
    ik=node.create_client(SetRobotPose,"/kinematics/set_pose_target")
    pub=node.create_publisher(ServosPosition,"/servo_controller",1)
    states={}
    def state_cb(msg):
        for s in msg.servo_state: states[int(s.id)]=int(s.position)
    node.create_subscription(ServoStateList,"/controller_manager/servo_states",state_cb,1)
    try:
        p=call(node,fk,GetRobotPose.Request()).pose; cur=[p.position.x,p.position.y,p.position.z]
        start_err=sum((cur[i]-START[i])**2 for i in range(3))**0.5
        target_err=sum((cur[i]-TARGET[i])**2 for i in range(3))**0.5
        print(f"当前FK: {cur}",flush=True); print(f"绝对目标: {TARGET}",flush=True)
        print("动作：+Y 4mm（纸面左），X/Z保持，pitch=50°",flush=True)
        if target_err<0.002: print("已接近目标，拒绝重复动作。",flush=True); return 0
        if start_err>0.006: raise RuntimeError("当前不在预期起点，拒绝动作")
        req=SetRobotPose.Request(); req.position=TARGET; req.pitch=PITCH; req.pitch_range=[PITCH,PITCH]; req.resolution=.5; req.duration=DURATION
        res=call(node,ik,req); pulse=[int(v) for v in res.pulse]; rpy=list(res.rpy)
        print("IK pulse:",pulse,"rpy:",rpy,flush=True)
        if len(pulse)!=5 or len(rpy)<2 or abs(float(rpy[1])-PITCH)>1: raise RuntimeError("IK检查失败")
        deadline=time.time()+10
        while pub.get_subscription_count()<1 and time.time()<deadline: rclpy.spin_once(node,timeout_sec=.2)
        if pub.get_subscription_count()<1: raise RuntimeError("/servo_controller无订阅者")
        msg=ServosPosition(); msg.duration=DURATION; msg.position_unit="pulse"
        for sid,val in zip((6,5,4,3,2),pulse):
            s=ServoPosition(); s.id=sid; s.position=float(val); msg.position.append(s)
        pub.publish(msg); rclpy.spin_once(node,timeout_sec=.5); print("动作已发送，等待反馈",flush=True); time.sleep(DURATION+1)
        for _ in range(5): rclpy.spin_once(node,timeout_sec=.2)
        print("舵机反馈:",{k:states.get(k) for k in (6,5,4,3,2)},flush=True)
        p=call(node,fk,GetRobotPose.Request()).pose; final=[p.position.x,p.position.y,p.position.z]
        print("动作后FK:",final,flush=True); print("误差mm:",[(final[i]-TARGET[i])*1000 for i in range(3)],flush=True)
        print("保持当前位置，不回home，不闭合。重新测左右偏差。",flush=True); return 0
    finally: node.destroy_node(); rclpy.shutdown()

if __name__=="__main__": raise SystemExit(main())
