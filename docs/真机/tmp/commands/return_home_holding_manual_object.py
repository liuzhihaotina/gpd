#!/usr/bin/env python3
"""Return held object to home; preserve closed gripper."""
import base64, os, subprocess, sys, time
from pathlib import Path
D=Path(__file__).resolve().parent;sys.path.insert(0,str(D))
from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
EXPECTED={6:493,5:487,4:762,3:125,2:590,1:550}
TARGET={6:500,5:600,4:825,3:110,2:500,1:550}
INNER=f'''import time,rclpy
from servo_controller_msgs.msg import ServoPosition,ServosPosition,ServoStateList
rclpy.init();n=rclpy.create_node("return_home_holding_manual_object");pub=n.create_publisher(ServosPosition,"/servo_controller",1);st={{}}
def cb(m):
 for s in m.servo_state:st[int(s.id)]=int(s.position)
n.create_subscription(ServoStateList,"/controller_manager/servo_states",cb,10)
try:
 for _ in range(50):rclpy.spin_once(n,timeout_sec=.2)
 actual={{i:st.get(i) for i in range(1,7)}};expected={EXPECTED!r};target={TARGET!r};print("before",actual,flush=True)
 for sid,v in expected.items():
  if actual.get(sid) is None or abs(actual[sid]-v)>8:raise RuntimeError(f"unexpected state {{actual}} expected {{expected}}")
 while pub.get_subscription_count()<1:rclpy.spin_once(n,timeout_sec=.2)
 msg=ServosPosition();msg.duration=8.;msg.position_unit="pulse"
 for sid in (6,5,4,3,2):
  x=ServoPosition();x.id=sid;x.position=float(target[sid]);msg.position.append(x)
 pub.publish(msg);print("sent home holding",target,flush=True);time.sleep(9)
 for _ in range(40):rclpy.spin_once(n,timeout_sec=.2)
 after={{i:st.get(i) for i in range(1,7)}};print("after",after,flush=True)
 for sid,v in target.items():
  if after.get(sid) is None or abs(after[sid]-v)>8:raise RuntimeError(f"feedback mismatch {{after}} expected {{target}}")
 print("home holding complete; object held; no open",flush=True)
finally:n.destroy_node();rclpy.shutdown()
'''
payload=base64.b64encode(INNER.encode()).decode();remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "+repr("export ROS_DOMAIN_ID=100;source /opt/ros/humble/setup.zsh;source /home/ubuntu/ros2_ws/install/setup.zsh;"+f"printf %s {payload}|base64 -d>/tmp/return_home_holding_manual_object.py;python3 /tmp/return_home_holding_manual_object.py"));env=dict(os.environ,SSHPASS=ARM_SSH_PASSWORD);r=subprocess.run(["sshpass","-e","ssh","-T","-o","StrictHostKeyChecking=no","-o","ConnectTimeout=10",ROBOT_SSH_TARGET,remote],env=env,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=110);print(r.stdout,end="");raise SystemExit(r.returncode)
