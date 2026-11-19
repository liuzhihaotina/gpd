#!/usr/bin/env python3
"""One readback-guarded ID2-only rotation at D435i observation high pose."""
import base64,os,subprocess,sys
from pathlib import Path
HERE=Path(__file__).resolve().parent;REMOTE='/tmp/test_cube_edge_id2_high_step.py';LOG=HERE/'test_cube_edge_id2_high_step.log'
if os.environ.get('CUBE_EDGE_STEP_INNER')!='1':
 from command_config import ARM_SSH_PASSWORD,ROBOT_SSH_TARGET
 payload=base64.b64encode(Path(__file__).read_bytes()).decode()
 remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
  "'export ROS_DOMAIN_ID=100;source /opt/ros/humble/setup.zsh;source /home/ubuntu/ros2_ws/install/setup.zsh;"
  f"printf %s {payload}|base64 -d>{REMOTE};CUBE_EDGE_STEP_INNER=1 python3 {REMOTE}'")
 env=os.environ.copy();env['SSHPASS']=ARM_SSH_PASSWORD;cmd=['sshpass','-e','ssh','-T','-o','StrictHostKeyChecking=no','-o','ConnectTimeout=10',ROBOT_SSH_TARGET,remote]
 r=subprocess.run(cmd,env=env,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=100);print(r.stdout,end='');LOG.write_text(r.stdout,encoding='utf-8');raise SystemExit(r.returncode)
import time,rclpy
from servo_controller_msgs.msg import ServoPosition,ServosPosition,ServoStateList
START={6:500,5:620,4:785,3:50,2:570,1:300};TARGET=385
rclpy.init();n=rclpy.create_node('test_cube_edge_id2_high_step');pub=n.create_publisher(ServosPosition,'/servo_controller',1);states={}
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
 m=ServosPosition();m.duration=5.;m.position_unit='pulse';s=ServoPosition();s.id=2;s.position=float(TARGET);m.position.append(s);pub.publish(m);print('sent ID2 only',TARGET,'ID1 remains open',flush=True)
 end=time.monotonic()+7
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.2)
 after={i:states.get(i) for i in range(1,7)};print('after',after,flush=True)
 if after.get(2) is None or abs(after[2]-TARGET)>8:raise RuntimeError(f'ID2 feedback mismatch {after}')
 for i,v in {1:300,3:50,4:785,5:620,6:500}.items():
  if after.get(i) is None or abs(after[i]-v)>8:raise RuntimeError(f'other servo drift ID{i}: {after}')
 print('ID2_HIGH_STEP_COMPLETE; no descent, no close',flush=True)
finally:n.destroy_node();rclpy.shutdown()
