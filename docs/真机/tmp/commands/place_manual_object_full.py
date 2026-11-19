#!/usr/bin/env python3
"""Return held object to original grasp point, release, and return home."""
import base64, os, subprocess, sys, time
from pathlib import Path
D=Path(__file__).resolve().parent;sys.path.insert(0,str(D))
from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
# Preserve manually verified wrist alignment throughout placement.
STAGES=[
 ('high',{6:500,5:600,4:825,3:110,2:500,1:550},{6:493,5:487,4:762,3:125,2:590,1:550}),
 ('near',{6:493,5:487,4:762,3:125,2:590,1:550},{6:493,5:507,4:881,3:224,2:590,1:550}),
 ('place',{6:493,5:507,4:881,3:224,2:590,1:550},{6:493,5:502,4:925,3:272,2:590,1:550}),
 ('open',{6:493,5:502,4:925,3:272,2:590,1:550},{6:493,5:502,4:925,3:272,2:590,1:300}),
 ('near_after_open',{6:493,5:502,4:925,3:272,2:590,1:300},{6:493,5:507,4:881,3:224,2:590,1:300}),
 ('high_after_open',{6:493,5:507,4:881,3:224,2:590,1:300},{6:493,5:487,4:762,3:125,2:590,1:300}),
 ('home_after_open',{6:493,5:487,4:762,3:125,2:590,1:300},{6:500,5:600,4:825,3:110,2:590,1:300}),
]

def run_remote(stage,expected,target):
 ids=(1,) if stage=='open' else (6,5,4,3,2)
 duration=2.0 if stage=='open' else 8.0
 inner=f'''import time,rclpy
from servo_controller_msgs.msg import ServoPosition,ServosPosition,ServoStateList
expected={expected!r};target={target!r};ids={ids!r};duration={duration!r}
rclpy.init();n=rclpy.create_node("place_manual_object_{stage}");pub=n.create_publisher(ServosPosition,"/servo_controller",1);st={{}}
def cb(m):
 for s in m.servo_state:st[int(s.id)]=int(s.position)
n.create_subscription(ServoStateList,"/controller_manager/servo_states",cb,10)
try:
 for _ in range(50):rclpy.spin_once(n,timeout_sec=.2)
 before={{i:st.get(i) for i in range(1,7)}};print("stage={stage} before",before,flush=True)
 for sid,v in expected.items():
  if before.get(sid) is None or abs(before[sid]-v)>8:raise RuntimeError(f"stage {stage} unexpected {{before}} expected {{expected}}")
 while pub.get_subscription_count()<1:rclpy.spin_once(n,timeout_sec=.2)
 msg=ServosPosition();msg.duration=duration;msg.position_unit="pulse"
 for sid in ids:
  x=ServoPosition();x.id=sid;x.position=float(target[sid]);msg.position.append(x)
 pub.publish(msg);print("stage={stage} sent",target,flush=True);time.sleep(duration+1.5)
 for _ in range(30):rclpy.spin_once(n,timeout_sec=.2)
 after={{i:st.get(i) for i in range(1,7)}};print("stage={stage} after",after,flush=True)
 for sid,v in target.items():
  if after.get(sid) is None or abs(after[sid]-v)>8:raise RuntimeError(f"stage {stage} feedback mismatch {{after}} target {{target}}")
finally:n.destroy_node();rclpy.shutdown()
'''
 payload=base64.b64encode(inner.encode()).decode()
 remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc " + repr(
  "export ROS_DOMAIN_ID=100;source /opt/ros/humble/setup.zsh;source /home/ubuntu/ros2_ws/install/setup.zsh;"+
  f"printf %s {payload}|base64 -d>/tmp/place_manual_object_{stage}.py;python3 /tmp/place_manual_object_{stage}.py"))
 env=dict(os.environ,SSHPASS=ARM_SSH_PASSWORD)
 r=subprocess.run(["sshpass","-e","ssh","-T","-o","StrictHostKeyChecking=no","-o","ConnectTimeout=10",ROBOT_SSH_TARGET,remote],env=env,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=100)
 print(r.stdout,end="")
 if r.returncode:raise SystemExit(r.returncode)

def main():
 for stage,expected,target in STAGES:
  run_remote(stage,expected,target)
 print('placement complete; final home; ID1 open',flush=True)
if __name__=='__main__':main()
