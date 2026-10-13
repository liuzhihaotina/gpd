#!/usr/bin/env python3
"""开发机入口：高位 pregrasp 只旋转 ID2 到中位500。

当前预期状态：ID6~2=[540,393,675,240,450]
动作：只发送 ID2=500；不发送 ID1，不改变 XYZ，不下降，不回home。
"""
import base64, os, subprocess, sys, time
from pathlib import Path

TARGET_ID2=500
EXPECTED={6:540,5:393,4:675,3:240,2:450}
HOST=None
REMOTE="/tmp/set_id2_pregrasp_home.py"
LOG=Path(__file__).resolve().parent/"set_id2_pregrasp_home.log"

if os.environ.get("ID2_PREGRASP_INNER")!="1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
    payload=base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
      "'export ROS_DOMAIN_ID=100; export need_compile=False; export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
      "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
      f"printf %s {payload} | base64 -d > {REMOTE}; ID2_PREGRASP_INNER=1 python3 {REMOTE}'")
    env=os.environ.copy(); env["SSHPASS"]=ARM_SSH_PASSWORD
    cmd=["sshpass","-e","ssh","-o","StrictHostKeyChecking=no","-o","ConnectTimeout=10",ROBOT_SSH_TARGET,remote]
    print(f"连接 {ROBOT_SSH_TARGET} / ArmPiUltra",flush=True)
    print("只把高位pregrasp的ID2从450转到500；不发送ID1。",flush=True)
    lines=[]
    with subprocess.Popen(cmd,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1) as p:
        assert p.stdout is not None
        for line in p.stdout: print(line,end='',flush=True); lines.append(line)
        rc=p.wait()
    LOG.write_text(''.join(lines),encoding='utf-8'); print(f"日志：{LOG}"); raise SystemExit(rc)

import rclpy
from kinematics_msgs.srv import GetRobotPose
from servo_controller_msgs.msg import ServoPosition, ServosPosition, ServoStateList


def pose(node, client):
    if not client.wait_for_service(timeout_sec=5): raise RuntimeError("get_current_pose不可用")
    f=client.call_async(GetRobotPose.Request()); rclpy.spin_until_future_complete(node,f,timeout_sec=12)
    if not f.done() or f.result() is None: raise RuntimeError("get_current_pose超时")
    return f.result().pose

def main():
    rclpy.init(); node=rclpy.create_node("set_id2_pregrasp_home")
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
                raise RuntimeError(f"ID{sid}状态异常：实际={actual.get(sid)}，期望={expected}；拒绝动作")
        p=pose(node,fk); print(f"动作前FK: x={p.position.x:.6f} y={p.position.y:.6f} z={p.position.z:.6f}",flush=True)
        deadline=time.time()+10
        while pub.get_subscription_count()<1 and time.time()<deadline: rclpy.spin_once(node,timeout_sec=.2)
        if pub.get_subscription_count()<1: raise RuntimeError("/servo_controller无订阅者")
        msg=ServosPosition(); msg.duration=3.0; msg.position_unit="pulse"
        item=ServoPosition(); item.id=2; item.position=float(TARGET_ID2); msg.position.append(item)
        pub.publish(msg); rclpy.spin_once(node,timeout_sec=.5); print("已发送仅ID2=500，等待反馈",flush=True); time.sleep(4)
        for _ in range(5): rclpy.spin_once(node,timeout_sec=.2)
        print("动作后反馈:",{i:states.get(i) for i in (6,5,4,3,2,1)},flush=True)
        p=pose(node,fk); print(f"动作后FK: x={p.position.x:.6f} y={p.position.y:.6f} z={p.position.z:.6f}",flush=True)
        print("保持高位pregrasp；不下降、不闭合、不回home。",flush=True)
        return 0
    finally: node.destroy_node(); rclpy.shutdown()
if __name__=='__main__': raise SystemExit(main())
