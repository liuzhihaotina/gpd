#!/usr/bin/env python3
"""Execute blind-angle D435i historical-frame fused grasp.

Current object direction estimated from complete observation; high-view
occlusion is expected. Release only at place pose, then retreat/home.
"""
import base64, os, subprocess, sys, time
from pathlib import Path
HERE=Path(__file__).resolve().parent;sys.path.insert(0,str(HERE))
from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
STAGES=[
 ('high',{6:500,5:620,4:785,3:50,2:500,1:300},{6:575,5:374,4:613,3:89,2:625,1:300},(6,5,4,3,2),10.),
 ('near',{6:575,5:374,4:613,3:89,2:625,1:300},{6:575,5:415,4:774,3:209,2:625,1:300},(6,5,4,3,2),10.),
 ('grasp',{6:575,5:415,4:774,3:209,2:625,1:300},{6:575,5:413,4:820,3:256,2:625,1:300},(6,5,4,3,2),10.),
 ('close',{6:575,5:413,4:820,3:256,2:625,1:300},{6:575,5:413,4:820,3:256,2:625,1:550},(1,),2.),
 ('lift',{6:575,5:413,4:820,3:256,2:625,1:550},{6:575,5:415,4:774,3:209,2:625,1:550},(6,5,4,3,2),10.),
 ('retreat',{6:575,5:415,4:774,3:209,2:625,1:550},{6:575,5:374,4:613,3:89,2:625,1:550},(6,5,4,3,2),10.),
 ('place',{6:575,5:374,4:613,3:89,2:625,1:550},{6:575,5:413,4:820,3:256,2:625,1:550},(6,5,4,3,2),10.),
 ('release',{6:575,5:413,4:820,3:256,2:625,1:550},{6:575,5:413,4:820,3:256,2:625,1:300},(1,),2.),
 ('retreat_after_release',{6:575,5:413,4:820,3:256,2:625,1:300},{6:575,5:374,4:613,3:89,2:625,1:300},(6,5,4,3,2),10.),
 ('home_after_release',{6:575,5:374,4:613,3:89,2:625,1:300},{6:500,5:600,4:825,3:110,2:500,1:300},(6,5,4,3,2),10.),
]
INNER=r'''import time,rclpy
from servo_controller_msgs.msg import ServoPosition,ServosPosition,ServoStateList
stages=__STAGES__;names=[x[0] for x in stages]
if not names.index('place')<names.index('release')<names.index('home_after_release'):raise RuntimeError('safety order failed')
rclpy.init();n=rclpy.create_node('execute_blind_cube_history_fused_id2_625');p=n.create_publisher(ServosPosition,'/servo_controller',1);states={}
def cb(m):
 for s in m.servo_state:states[int(s.id)]=int(s.position)
n.create_subscription(ServoStateList,'/controller_manager/servo_states',cb,10)
def spin(t):
 e=time.monotonic()+t
 while time.monotonic()<e:rclpy.spin_once(n,timeout_sec=.2)
try:
 spin(3)
 for name,expected,target,ids,dur in stages:
  actual={i:states.get(i) for i in range(1,7)};print('stage',name,'before',actual,flush=True)
  for i,v in expected.items():
   if actual.get(i) is None or abs(actual[i]-v)>8:raise RuntimeError(f'{name} state mismatch {actual} expected {expected}')
  while p.get_subscription_count()<1:rclpy.spin_once(n,timeout_sec=.2)
  m=ServosPosition();m.duration=float(dur);m.position_unit='pulse'
  for i in ids:
   s=ServoPosition();s.id=i;s.position=float(target[i]);m.position.append(s)
  p.publish(m);print('stage',name,'sent',target,'ids',ids,flush=True);spin(dur+1.5)
  after={i:states.get(i) for i in range(1,7)};print('stage',name,'after',after,flush=True)
  for i,v in target.items():
   if after.get(i) is None or abs(after[i]-v)>8:raise RuntimeError(f'{name} feedback mismatch {after} target {target}')
 print('BLIND_HISTORY_FUSED_CYCLE_COMPLETE',flush=True)
finally:n.destroy_node();rclpy.shutdown()
'''
payload=base64.b64encode(INNER.replace('__STAGES__',repr(STAGES)).encode()).decode()
remote=('docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc '+repr('export ROS_DOMAIN_ID=100;source /opt/ros/humble/setup.zsh;source /home/ubuntu/ros2_ws/install/setup.zsh;printf %s '+payload+'|base64 -d>/tmp/execute_blind_cube_history_fused_id2_625.py;python3 /tmp/execute_blind_cube_history_fused_id2_625.py'))
env=dict(os.environ,SSHPASS=ARM_SSH_PASSWORD);r=subprocess.run(['sshpass','-e','ssh','-T','-o','StrictHostKeyChecking=no','-o','ConnectTimeout=10',ROBOT_SSH_TARGET,remote],env=env,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=420);print(r.stdout,end='');raise SystemExit(r.returncode)
