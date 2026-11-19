#!/usr/bin/env python3
"""Move near -> grasp with manually confirmed wrist alignment; no close."""
import base64, os, subprocess, sys, time
from pathlib import Path
D=Path(__file__).resolve().parent; sys.path.insert(0,str(D))
from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
EXPECTED={6:493,5:507,4:881,3:224,2:590,1:300}
TARGET={6:493,5:502,4:925,3:272,2:590,1:300}
INNER=f'''import time,rclpy
from servo_controller_msgs.msg import ServoPosition,ServosPosition,ServoStateList
from kinematics_msgs.srv import GetRobotPose
rclpy.init();n=rclpy.create_node("execute_manual_aligned_grasp");pub=n.create_publisher(ServosPosition,"/servo_controller",1);st={{}};fk=n.create_client(GetRobotPose,"/kinematics/get_current_pose")
def cb(m):
 for s in m.servo_state:st[int(s.id)]=int(s.position)
n.create_subscription(ServoStateList,"/controller_manager/servo_states",cb,10)
def pose(label):
 if not fk.wait_for_service(timeout_sec=5):raise RuntimeError("FK unavailable")
 f=fk.call_async(GetRobotPose.Request());rclpy.spin_until_future_complete(n,f,timeout_sec=12);p=f.result().pose;print(label,"FK",p.position.x,p.position.y,p.position.z,flush=True)
try:
 for _ in range(50):rclpy.spin_once(n,timeout_sec=.2)
 actual={{i:st.get(i) for i in range(1,7)}};expected={EXPECTED!r};target={TARGET!r};print("before",actual,flush=True)
 for sid,v in expected.items():
  if actual.get(sid) is None or abs(actual[sid]-v)>8:raise RuntimeError(f"unexpected state {{actual}} expected {{expected}}")
 pose("before")
 while pub.get_subscription_count()<1:rclpy.spin_once(n,timeout_sec=.2)
 msg=ServosPosition();msg.duration=8.;msg.position_unit="pulse"
 for sid in (6,5,4,3,2):
  x=ServoPosition();x.id=sid;x.position=float(target[sid]);msg.position.append(x)
 pub.publish(msg);print("sent grasp pose",target,flush=True);time.sleep(9)
 for _ in range(40):rclpy.spin_once(n,timeout_sec=.2)
 after={{i:st.get(i) for i in range(1,7)}};print("after",after,flush=True)
 for sid,v in target.items():
  if after.get(sid) is None or abs(after[sid]-v)>8:raise RuntimeError(f"feedback mismatch {{after}} target {{target}}")
 pose("after");print("grasp pose complete; stop; no close",flush=True)
finally:n.destroy_node();rclpy.shutdown()
'''
payload=base64.b64encode(INNER.encode()).decode();remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "+repr("export ROS_DOMAIN_ID=100;source /opt/ros/humble/setup.zsh;source /home/ubuntu/ros2_ws/install/setup.zsh;"+f"printf %s {payload}|base64 -d>/tmp/execute_manual_aligned_grasp.py;python3 /tmp/execute_manual_aligned_grasp.py"));env=dict(os.environ,SSHPASS=ARM_SSH_PASSWORD);r=subprocess.run(["sshpass","-e","ssh","-T","-o","StrictHostKeyChecking=no","-o","ConnectTimeout=10",ROBOT_SSH_TARGET,remote],env=env,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=110);print(r.stdout,end="");raise SystemExit(r.returncode)
