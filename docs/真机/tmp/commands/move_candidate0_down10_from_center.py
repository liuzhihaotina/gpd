#!/usr/bin/env python3
"""开发机入口：candidate 0 从当前居中位置下降10mm。

当前实际FK约：[0.262470, 0.053496, 0.050686]
目标：[0.262470, 0.053496, 0.040686]
pitch=40°，ID2=559。

只发送ID6~ID2；ID1不发送；不闭合、不回home。
下降后停止，等待人工测量，不自动继续。
"""
import base64, os, re, subprocess, sys, time
from pathlib import Path

REMOTE="/tmp/move_candidate0_down10_from_center.py"
LOG=Path(__file__).resolve().parent/"move_candidate0_down10_from_center.log"
TARGET=[0.262470,0.053496,0.040686]
PITCH=40.0
ID2=559
DURATION=5.0
EXPECTED={6:548,5:399,4:837,3:396,2:559}

if os.environ.get("DOWN20MORE_INNER")!="1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
    payload=base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
      "'export ROS_DOMAIN_ID=100; export need_compile=False; export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
      "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
      f"printf %s {payload} | base64 -d > {REMOTE}; DOWN20MORE_INNER=1 python3 {REMOTE}'")
    env=os.environ.copy(); env["SSHPASS"]=ARM_SSH_PASSWORD
    cmd=["sshpass","-e","ssh","-o","StrictHostKeyChecking=no","-o","ConnectTimeout=10",ROBOT_SSH_TARGET,remote]
    print(f"连接 {ROBOT_SSH_TARGET} / ArmPiUltra",flush=True)
    print("动作：从居中位置下降10mm；预计仍留约13mm间隙；不闭合、不回home。",flush=True)
    lines=[]
    with subprocess.Popen(cmd,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1) as p:
        assert p.stdout is not None
        for line in p.stdout: print(line,end='',flush=True); lines.append(line)
        rc=p.wait()
    LOG.write_text(''.join(lines),encoding='utf-8'); print(f"日志：{LOG}"); raise SystemExit(rc)

import rclpy
from kinematics_msgs.srv import GetRobotPose
from servo_controller_msgs.msg import ServoPosition, ServosPosition, ServoStateList

def get_pose(node,client):
    if not client.wait_for_service(timeout_sec=5): raise RuntimeError("get_current_pose不可用")
    f=client.call_async(GetRobotPose.Request()); rclpy.spin_until_future_complete(node,f,timeout_sec=12)
    if not f.done() or f.result() is None: raise RuntimeError("get_current_pose超时")
    return f.result().pose

def ik_cli():
    request=("{position: [%0.8f, %0.8f, %0.8f], pitch: 40.0, "
             "pitch_range: [40.0, 40.0], resolution: 0.5, duration: 5.0}"
             % tuple(TARGET))
    r=subprocess.run(["timeout","20","ros2","service","call","/kinematics/set_pose_target",
                      "kinematics_msgs/srv/SetRobotPose",request],capture_output=True,text=True)
    out=r.stdout+'\n'+r.stderr
    m=re.search(r"pulse=\[([^\]]*)\].*?rpy=\[([^\]]*)\]",out,re.S)
    if r.returncode or not m: raise RuntimeError("IK失败：\n"+out[-2000:])
    pulse=[int(float(v.strip())) for v in m.group(1).split(',') if v.strip()]
    rpy=[float(v.strip()) for v in m.group(2).split(',') if v.strip()]
    if len(pulse)!=5 or len(rpy)<2 or abs(rpy[1]-40)>1: raise RuntimeError(f"IK检查失败 pulse={pulse} rpy={rpy}")
    pulse[4]=ID2
    return pulse,rpy

def main():
    rclpy.init(); node=rclpy.create_node("move_candidate0_down20_more")
    fk=node.create_client(GetRobotPose,"/kinematics/get_current_pose")
    pub=node.create_publisher(ServosPosition,"/servo_controller",1)
    states={}
    def cb(msg):
        for s in msg.servo_state: states[int(s.id)]=int(s.position)
    node.create_subscription(ServoStateList,"/controller_manager/servo_states",cb,1)
    try:
        for _ in range(10): rclpy.spin_once(node,timeout_sec=.2)
        actual={i:states.get(i) for i in (6,5,4,3,2,1)}
        print("动作前反馈:",actual,flush=True)
        for sid,expected in EXPECTED.items():
            if actual.get(sid) is None or abs(actual[sid]-expected)>8:
                raise RuntimeError(f"ID{sid}状态异常：实际={actual.get(sid)}，期望={expected}；拒绝从居中位置下降")
        pose=get_pose(node,fk); print(f"动作前FK: x={pose.position.x:.6f} y={pose.position.y:.6f} z={pose.position.z:.6f}",flush=True)
        pulse,rpy=ik_cli(); print("IK rpy:",rpy,"发送pulse:",pulse,flush=True)
        deadline=time.time()+10
        while pub.get_subscription_count()<1 and time.time()<deadline: rclpy.spin_once(node,timeout_sec=.2)
        if pub.get_subscription_count()<1: raise RuntimeError("/servo_controller无订阅者")
        msg=ServosPosition(); msg.duration=DURATION; msg.position_unit="pulse"
        for sid,val in zip((6,5,4,3,2),pulse):
            s=ServoPosition(); s.id=sid; s.position=float(val); msg.position.append(s)
        pub.publish(msg); rclpy.spin_once(node,timeout_sec=.5); print("居中位置下降10mm动作已发送",flush=True); time.sleep(DURATION+1)
        for _ in range(5): rclpy.spin_once(node,timeout_sec=.2)
        print("动作后反馈:",{i:states.get(i) for i in (6,5,4,3,2,1)},flush=True)
        pose=get_pose(node,fk); print(f"动作后FK: x={pose.position.x:.6f} y={pose.position.y:.6f} z={pose.position.z:.6f}",flush=True)
        print("保持当前位置；不再自动下降、不闭合、不回home。",flush=True)
        return 0
    finally: node.destroy_node(); rclpy.shutdown()
if __name__=='__main__': raise SystemExit(main())
