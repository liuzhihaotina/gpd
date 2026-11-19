#!/usr/bin/env python3
"""Close gripper once at manually aligned grasp pose; no lift."""
import base64, os, subprocess, sys, time
from pathlib import Path
D=Path(__file__).resolve().parent; sys.path.insert(0,str(D))
from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
EXPECTED={6:493,5:502,4:925,3:272,2:590,1:300}
TARGET=550
INNER=f'''import time,rclpy
from servo_controller_msgs.msg import ServoPosition,ServosPosition,ServoStateList
rclpy.init();n=rclpy.create_node("close_manual_aligned_grasp");pub=n.create_publisher(ServosPosition,"/servo_controller",1);st={{}}
def cb(m):
 for s in m.servo_state:st[int(s.id)]=int(s.position)
n.create_subscription(ServoStateList,"/controller_manager/servo_states",cb,10)
try:
 for _ in range(50):rclpy.spin_once(n,timeout_sec=.2)
 actual={{i:st.get(i) for i in range(1,7)}};expected={EXPECTED!r};print("before",actual,flush=True)
 for sid,v in expected.items():
  if actual.get(sid) is None or abs(actual[sid]-v)>8:raise RuntimeError(f"unexpected state {{actual}} expected {{expected}}")
 while pub.get_subscription_count()<1:rclpy.spin_once(n,timeout_sec=.2)
 msg=ServosPosition();msg.duration=2.;msg.position_unit="pulse";x=ServoPosition();x.id=1;x.position=float({TARGET});msg.position.append(x)
 pub.publish(msg);print("sent close ID1",{TARGET},flush=True);time.sleep(3.5)
 for _ in range(20):rclpy.spin_once(n,timeout_sec=.2)
 after={{i:st.get(i) for i in range(1,7)}};print("after",after,flush=True)
 if after.get(1) is None or abs(after[1]-{TARGET})>8:raise RuntimeError(f"feedback mismatch {{after}}")
 print("close complete; no lift",flush=True)
finally:n.destroy_node();rclpy.shutdown()
'''
payload=base64.b64encode(INNER.encode()).decode()
remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "+repr("export ROS_DOMAIN_ID=100;source /opt/ros/humble/setup.zsh;source /home/ubuntu/ros2_ws/install/setup.zsh;"+f"printf %s {payload}|base64 -d>/tmp/close_manual_aligned_grasp.py;python3 /tmp/close_manual_aligned_grasp.py"))
env=dict(os.environ,SSHPASS=ARM_SSH_PASSWORD)
r=subprocess.run(["sshpass","-e","ssh","-T","-o","StrictHostKeyChecking=no","-o","ConnectTimeout=10",ROBOT_SSH_TARGET,remote],env=env,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=70)
print(r.stdout,end="");raise SystemExit(r.returncode)
