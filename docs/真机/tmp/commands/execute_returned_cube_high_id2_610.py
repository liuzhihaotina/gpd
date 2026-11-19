#!/usr/bin/env python3
"""Move to fresh returned-cube high pose with edge-calibrated ID2=610 only."""
import base64,os,subprocess,sys
from pathlib import Path
HERE=Path(__file__).resolve().parent;REMOTE='/tmp/execute_returned_cube_high_id2_610.py';LOG=HERE/'execute_returned_cube_high_id2_610.log'
if os.environ.get('RETURNED_CUBE_HIGH_INNER')!='1':
 from command_config import ARM_SSH_PASSWORD,ROBOT_SSH_TARGET
 payload=base64.b64encode(Path(__file__).read_bytes()).decode()
 remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
  "'export ROS_DOMAIN_ID=100;source /opt/ros/humble/setup.zsh;source /home/ubuntu/ros2_ws/install/setup.zsh;"
  f"printf %s {payload}|base64 -d>{REMOTE};RETURNED_CUBE_HIGH_INNER=1 python3 {REMOTE}'")
 env=os.environ.copy();env['SSHPASS']=ARM_SSH_PASSWORD;cmd=['sshpass','-e','ssh','-T','-o','StrictHostKeyChecking=no','-o','ConnectTimeout=10',ROBOT_SSH_TARGET,remote]
 r=subprocess.run(cmd,env=env,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=120);print(r.stdout,end='');LOG.write_text(r.stdout,encoding='utf-8');raise SystemExit(r.returncode)
import time,rclpy
from servo_controller_msgs.msg import ServoPosition,ServosPosition,ServoStateList
START={6:500,5:620,4:785,3:50,2:500,1:300};TARGET={6:511,5:492,4:768,3:126,2:610,1:300}
rclpy.init();n=rclpy.create_node('execute_returned_cube_high_id2_610');pub=n.create_publisher(ServosPosition,'/servo_controller',1);states={}
def cb(m):
 for s in m.servo_state:states[int(s.id)]=int(s.position)
n.create_subscription(ServoStateList,'/controller_manager/servo_states',cb,10)
try:
 end=time.monotonic()+3
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.2)
 actual={i:states.get(i) for i in range(1,7)};print('before',actual,flush=True)
 for i,v in START.items():
  if actual.get(i) is None or abs(actual[i]-v)>10:raise RuntimeError(f'state mismatch {actual} expected {START}')
 while pub.get_subscription_count()<1:rclpy.spin_once(n,timeout_sec=.2)
 m=ServosPosition();m.duration=8.;m.position_unit='pulse'
 for i in (6,5,4,3,2):
  s=ServoPosition();s.id=i;s.position=float(TARGET[i]);m.position.append(s)
 pub.publish(m);print('sent high only',TARGET,'ID1 remains open',flush=True)
 end=time.monotonic()+10
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.2)
 after={i:states.get(i) for i in range(1,7)};print('after',after,flush=True)
 for i,v in TARGET.items():
  if after.get(i) is None or abs(after[i]-v)>10:raise RuntimeError(f'feedback mismatch {after} target {TARGET}')
 print('HIGH_ONLY_COMPLETE; no near, no grasp, no close',flush=True)
finally:n.destroy_node();rclpy.shutdown()
