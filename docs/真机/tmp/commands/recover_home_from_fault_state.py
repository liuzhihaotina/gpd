#!/usr/bin/env python3
"""从已确认安全的异常状态恢复机械臂 home。

允许起点：ID6~2=[700,500,500,500,500]，ID1=500。
目标：ID6~2=[500,600,825,110,500]。
只发送ID6~ID2；ID1不发送；动作后停止。
"""
import base64, os, subprocess, sys, time
from pathlib import Path

SCRIPT_DIR=Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path: sys.path.insert(0,str(SCRIPT_DIR))
REMOTE="/tmp/recover_home_from_fault_state.py"
LOG=SCRIPT_DIR/"recover_home_from_fault_state.log"
EXPECTED={6:700,5:500,4:500,3:500,2:500}
HOME={6:500,5:600,4:825,3:110,2:500}

if os.environ.get("RECOVER_HOME_FAULT_INNER")!="1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
    payload=base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
      "'export ROS_DOMAIN_ID=100; export need_compile=False; export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
      "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
      f"printf %s {payload} | base64 -d > {REMOTE}; RECOVER_HOME_FAULT_INNER=1 python3 {REMOTE}'")
    env=os.environ.copy(); env["SSHPASS"]=ARM_SSH_PASSWORD
    cmd=["sshpass","-e","ssh","-o","StrictHostKeyChecking=no","-o","ConnectTimeout=10",ROBOT_SSH_TARGET,remote]
    print(f"连接 {ROBOT_SSH_TARGET} / ArmPiUltra",flush=True)
    print("从已确认安全的异常状态恢复home；ID1不发送。",flush=True)
    lines=[]
    with subprocess.Popen(cmd,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1) as p:
        assert p.stdout is not None
        for line in p.stdout: print(line,end="",flush=True); lines.append(line)
        rc=p.wait()
    LOG.write_text("".join(lines),encoding="utf-8"); print(f"日志：{LOG}"); raise SystemExit(rc)

import rclpy
from servo_controller_msgs.msg import ServoPosition, ServosPosition, ServoStateList

def main():
    rclpy.init(); node=rclpy.create_node("recover_home_from_fault_state")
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
                raise RuntimeError(f"ID{sid}起点异常：实际={actual.get(sid)}，期望={expected}；拒绝回home")
        deadline=time.time()+10
        while pub.get_subscription_count()<1 and time.time()<deadline: rclpy.spin_once(node,timeout_sec=.2)
        if pub.get_subscription_count()<1: raise RuntimeError("/servo_controller无订阅者")
        msg=ServosPosition(); msg.duration=8.0; msg.position_unit="pulse"
        for sid,value in HOME.items():
            item=ServoPosition(); item.id=sid; item.position=float(value); msg.position.append(item)
        pub.publish(msg); rclpy.spin_once(node,timeout_sec=.5)
        print("回home动作已发送；ID1未发送。",flush=True)
        time.sleep(10)
        for _ in range(8): rclpy.spin_once(node,timeout_sec=.2)
        print("动作后反馈:",{i:states.get(i) for i in (6,5,4,3,2,1)},flush=True)
        print("动作结束；不继续动作。",flush=True)
        return 0
    finally:
        node.destroy_node(); rclpy.shutdown()
if __name__=="__main__": raise SystemExit(main())
