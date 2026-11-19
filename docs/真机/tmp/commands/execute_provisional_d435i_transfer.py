#!/usr/bin/env python3
"""Execute one provisional high transfer only; no close/descent."""
import base64,os,subprocess,sys,time
from pathlib import Path
D=Path(__file__).resolve().parent;sys.path.insert(0,str(D))
from command_config import ARM_SSH_PASSWORD,ROBOT_SSH_TARGET
EXPECTED={6:500,5:620,4:785,3:80,2:500,1:300}
TARGET={6:442,5:535,4:795,3:197,2:500,1:300}
INNER=f'''import time
import rclpy
from servo_controller_msgs.msg import ServoPosition,ServosPosition,ServoStateList
rclpy.init();n=rclpy.create_node("execute_provisional_d435i_transfer");pub=n.create_publisher(ServosPosition,"/servo_controller",1);st={{}}
def cb(m):
 for s in m.servo_state:st[int(s.id)]=int(s.position)
n.create_subscription(ServoStateList,"/controller_manager/servo_states",cb,10)
try:
 for _ in range(50):rclpy.spin_once(n,timeout_sec=.2)
 actual={{i:st.get(i) for i in range(1,7)}};expected={EXPECTED!r};target={TARGET!r};print("before",actual,flush=True)
 for sid,v in expected.items():
  if actual.get(sid) is None or abs(actual[sid]-v)>8:raise RuntimeError(f"unexpected current state {{actual}} expected {{expected}}")
 while pub.get_subscription_count()<1:rclpy.spin_once(n,timeout_sec=.2)
 msg=ServosPosition();msg.duration=8.;msg.position_unit="pulse"
 for sid in (6,5,4,3,2):
  x=ServoPosition();x.id=sid;x.position=float(target[sid]);msg.position.append(x)
pub.publish(msg);print("sent provisional high transfer",target,flush=True);time.sleep(9)
 for _ in range(40):rclpy.spin_once(n,timeout_sec=.2)
 after={{i:st.get(i) for i in range(1,7)}};print("after",after,flush=True)
 for sid,v in target.items():
  if after.get(sid) is None or abs(after[sid]-v)>8:raise RuntimeError(f"feedback mismatch {{after}} target={{target}}")
 print("transfer complete; stop; no descent/no close",flush=True)
finally:n.destroy_node();rclpy.shutdown()
'''
# Fix accidental indentation before publish in generated code.
INNER=INNER.replace("\npub.publish", "\n pub.publish").replace("\n for _ in range(40)","\n for _ in range(40)")
payload=base64.b64encode(INNER.encode()).decode()
remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "+repr("export ROS_DOMAIN_ID=100;source /opt/ros/humble/setup.zsh;source /home/ubuntu/ros2_ws/install/setup.zsh;"+f"printf %s {payload}|base64 -d >/tmp/execute_provisional_d435i_transfer.py;python3 /tmp/execute_provisional_d435i_transfer.py"))
env=dict(os.environ,SSHPASS=ARM_SSH_PASSWORD)
r=subprocess.run(["sshpass","-e","ssh","-T","-o","StrictHostKeyChecking=no","-o","ConnectTimeout=10",ROBOT_SSH_TARGET,remote],env=env,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=80)
print(r.stdout,end="");raise SystemExit(r.returncode)
