#!/usr/bin/env python3
"""从已确认对齐的高位 pregrasp 直接移动到已验证抓取位。

当前预期：
  ID6~2=[540,393,675,240,559]
  ID1=300（张开）

已验证成功抓取位：
  ID6~2=[538,365,885,478,513]
  pitch=40°；ID2=513

只发送 ID6~ID2；ID1保持300；不闭合；不抬升；不回home。
到位后停止，等待人工确认，再单独闭合。
"""
import base64, os, subprocess, sys, time
from pathlib import Path

SCRIPT_DIR=Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path: sys.path.insert(0,str(SCRIPT_DIR))
REMOTE="/tmp/move_candidate0_direct_validated_grasp.py"
LOG=SCRIPT_DIR/"move_candidate0_direct_validated_grasp.log"
EXPECTED={6:540,5:393,4:675,3:240,2:559}
EXPECTED_ID1=300
TARGET={6:538,5:365,4:885,3:478,2:513}
DURATION=8.0

if os.environ.get("DIRECT_VALIDATED_GRASP_INNER")!="1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
    payload=base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
      "'export ROS_DOMAIN_ID=100; export need_compile=False; export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
      "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
      f"printf %s {payload} | base64 -d > {REMOTE}; DIRECT_VALIDATED_GRASP_INNER=1 python3 {REMOTE}'")
    env=os.environ.copy(); env["SSHPASS"]=ARM_SSH_PASSWORD
    cmd=["sshpass","-e","ssh","-o","StrictHostKeyChecking=no","-o","ConnectTimeout=10",ROBOT_SSH_TARGET,remote]
    print(f"连接 {ROBOT_SSH_TARGET} / ArmPiUltra",flush=True)
    print("直接移动到已验证抓取位；夹爪保持张开；不闭合、不抬升、不回home。",flush=True)
    lines=[]
    with subprocess.Popen(cmd,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1) as p:
        assert p.stdout is not None
        for line in p.stdout: print(line,end="",flush=True); lines.append(line)
        rc=p.wait()
    LOG.write_text("".join(lines),encoding="utf-8"); print(f"日志：{LOG}"); raise SystemExit(rc)

import rclpy
from kinematics_msgs.srv import GetRobotPose
from servo_controller_msgs.msg import ServoPosition, ServosPosition, ServoStateList

def get_pose(node,client):
    if not client.wait_for_service(timeout_sec=5): raise RuntimeError("get_current_pose不可用")
    f=client.call_async(GetRobotPose.Request()); rclpy.spin_until_future_complete(node,f,timeout_sec=12)
    if not f.done() or f.result() is None: raise RuntimeError("get_current_pose超时")
    return f.result().pose

def main():
    rclpy.init(); node=rclpy.create_node("move_candidate0_direct_validated_grasp")
    pose_client=node.create_client(GetRobotPose,"/kinematics/get_current_pose")
    pub=node.create_publisher(ServosPosition,"/servo_controller",1); states={}
    def cb(msg):
        for s in msg.servo_state: states[int(s.id)]=int(s.position)
    node.create_subscription(ServoStateList,"/controller_manager/servo_states",cb,10)
    try:
        deadline=time.time()+12
        while time.time()<deadline:
            rclpy.spin_once(node,timeout_sec=.2)
            if all(states.get(i) is not None for i in range(1,7)): break
        actual={i:states.get(i) for i in (6,5,4,3,2,1)}
        print("动作前反馈:",actual,flush=True)
        for sid,expected in EXPECTED.items():
            if actual.get(sid) is None or abs(actual[sid]-expected)>8:
                raise RuntimeError(f"ID{sid}状态异常：实际={actual.get(sid)}，期望={expected}；拒绝下降")
        if actual.get(1) is None or abs(actual[1]-EXPECTED_ID1)>8:
            raise RuntimeError(f"ID1当前={actual.get(1)}，期望300；拒绝下降")
        pose=get_pose(node,pose_client)
        print(f"动作前FK: x={pose.position.x:.6f} y={pose.position.y:.6f} z={pose.position.z:.6f}",flush=True)
        print("目标已验证pulse(ID6~2):",[TARGET[i] for i in (6,5,4,3,2)],flush=True)
        deadline=time.time()+10
        while pub.get_subscription_count()<1 and time.time()<deadline: rclpy.spin_once(node,timeout_sec=.2)
        if pub.get_subscription_count()<1: raise RuntimeError("/servo_controller无订阅者")
        msg=ServosPosition(); msg.duration=DURATION; msg.position_unit="pulse"
        for sid in (6,5,4,3,2):
            item=ServoPosition(); item.id=sid; item.position=float(TARGET[sid]); msg.position.append(item)
        pub.publish(msg); rclpy.spin_once(node,timeout_sec=.5)
        print("直接下降到已验证抓取位已发送；ID1保持300。",flush=True)
        time.sleep(DURATION+1)
        for _ in range(8): rclpy.spin_once(node,timeout_sec=.2)
        print("动作后反馈:",{i:states.get(i) for i in (6,5,4,3,2,1)},flush=True)
        pose=get_pose(node,pose_client)
        print(f"动作后FK: x={pose.position.x:.6f} y={pose.position.y:.6f} z={pose.position.z:.6f}",flush=True)
        print("保持抓取位；不闭合、不抬升、不回home。",flush=True)
        return 0
    finally:
        node.destroy_node(); rclpy.shutdown()
if __name__=='__main__': raise SystemExit(main())
