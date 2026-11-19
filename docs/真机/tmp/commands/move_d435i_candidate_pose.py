#!/usr/bin/env python3
"""Move ArmPi to selected D435i observation pose; keep gripper open."""
import base64, os, subprocess, sys, time
from pathlib import Path
D=Path(__file__).resolve().parent
sys.path.insert(0,str(D))
from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
HOME={6:500,5:600,4:825,3:110,2:500,1:300}
TARGET={6:500,5:620,4:785,3:80,2:500,1:300}
INNER='''import time
import rclpy
from servo_controller_msgs.msg import ServoPosition, ServosPosition, ServoStateList
rclpy.init(); n=rclpy.create_node("move_d435i_candidate_pose")
pub=n.create_publisher(ServosPosition,"/servo_controller",1); st={}
def cb(m):
 for s in m.servo_state: st[int(s.id)]=int(s.position)
n.create_subscription(ServoStateList,"/controller_manager/servo_states",cb,10)
try:
 for _ in range(50): rclpy.spin_once(n,timeout_sec=.2)
 actual={i:st.get(i) for i in range(1,7)}; expected=__HOME__; print("before",actual,flush=True)
 for sid,v in expected.items():
  if actual.get(sid) is None or abs(actual[sid]-v)>8: raise RuntimeError(f"not home/open: {actual}")
 while pub.get_subscription_count()<1: rclpy.spin_once(n,timeout_sec=.2)
 msg=ServosPosition(); msg.duration=7.; msg.position_unit="pulse"; target=__TARGET__
 for sid in (6,5,4,3,2):
  x=ServoPosition(); x.id=sid; x.position=float(target[sid]); msg.position.append(x)
 pub.publish(msg); print("sent",target,flush=True); time.sleep(8)
 for _ in range(30): rclpy.spin_once(n,timeout_sec=.2)
 after={i:st.get(i) for i in range(1,7)}; print("after",after,flush=True)
 for sid,v in target.items():
  if after.get(sid) is None or abs(after[sid]-v)>8: raise RuntimeError(f"feedback mismatch {after} target={target}")
 print("candidate pose complete; stop. ID1 open; no descent/close.",flush=True)
finally:
 n.destroy_node(); rclpy.shutdown()
'''
INNER=INNER.replace("__HOME__",repr(HOME)).replace("__TARGET__",repr(TARGET))
payload=base64.b64encode(INNER.encode()).decode()
remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "+repr(
 "export ROS_DOMAIN_ID=100; source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "+
 f"printf %s {payload} | base64 -d > /tmp/move_d435i_candidate_pose.py; python3 /tmp/move_d435i_candidate_pose.py"))
env=dict(os.environ,SSHPASS=ARM_SSH_PASSWORD)
r=subprocess.run(["sshpass","-e","ssh","-T","-o","StrictHostKeyChecking=no","-o","ConnectTimeout=10",ROBOT_SSH_TARGET,remote],env=env,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=60)
print(r.stdout,end=""); raise SystemExit(r.returncode)
