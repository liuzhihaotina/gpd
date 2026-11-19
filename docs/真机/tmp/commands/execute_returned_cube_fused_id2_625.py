#!/usr/bin/env python3
"""Fused-history supervised grasp with edge-aligned ID2=625.

Historical complete RGB-D frame supplies object target. Current high view is
occluded and is not used for re-estimating object position. Release is at
place pose before final retreat/home.
"""
import base64,os,subprocess,sys,time
from pathlib import Path
D=Path(__file__).resolve().parent;sys.path.insert(0,str(D))
from command_config import ARM_SSH_PASSWORD,ROBOT_SSH_TARGET
STAGES=[
 ('align_high',{6:511,5:492,4:768,3:126,2:610,1:300},{6:511,5:492,4:768,3:126,2:625,1:300},(2,),3.0),
 ('near',{6:511,5:492,4:768,3:126,2:625,1:300},{6:511,5:512,4:886,3:224,2:625,1:300},(6,5,4,3,2),8.0),
 ('grasp',{6:511,5:512,4:886,3:224,2:625,1:300},{6:511,5:508,4:930,3:272,2:625,1:300},(6,5,4,3,2),8.0),
 ('close',{6:511,5:508,4:930,3:272,2:625,1:300},{6:511,5:508,4:930,3:272,2:625,1:550},(1,),2.0),
 ('lift',{6:511,5:508,4:930,3:272,2:625,1:550},{6:511,5:512,4:886,3:224,2:625,1:550},(6,5,4,3,2),8.0),
 ('retreat',{6:511,5:512,4:886,3:224,2:625,1:550},{6:511,5:492,4:768,3:126,2:625,1:550},(6,5,4,3,2),8.0),
 ('place',{6:511,5:492,4:768,3:126,2:625,1:550},{6:511,5:508,4:930,3:272,2:625,1:550},(6,5,4,3,2),8.0),
 ('release',{6:511,5:508,4:930,3:272,2:625,1:550},{6:511,5:508,4:930,3:272,2:625,1:300},(1,),2.0),
 ('retreat_after_release',{6:511,5:508,4:930,3:272,2:625,1:300},{6:511,5:492,4:768,3:126,2:625,1:300},(6,5,4,3,2),8.0),
 ('home_after_release',{6:511,5:492,4:768,3:126,2:625,1:300},{6:500,5:600,4:825,3:110,2:500,1:300},(6,5,4,3,2),8.0),
]
INNER=r'''import time,rclpy
from servo_controller_msgs.msg import ServoPosition,ServosPosition,ServoStateList
stages=__STAGES__
names=[x[0] for x in stages]
if names.index('place')>names.index('release') or names.index('release')>names.index('home_after_release'):
 raise RuntimeError('safety order failed')
if 'home_hold' in names: raise RuntimeError('home before release forbidden')
rclpy.init();n=rclpy.create_node('execute_returned_cube_fused_id2_625');pub=n.create_publisher(ServosPosition,'/servo_controller',1);states={}
def cb(m):
 for s in m.servo_state:states[int(s.id)]=int(s.position)
n.create_subscription(ServoStateList,'/controller_manager/servo_states',cb,10)
def spin(sec):
 end=time.monotonic()+sec
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.2)
try:
 spin(2)
 for name,expected,target,ids,duration in stages:
  actual={i:states.get(i) for i in range(1,7)};print('stage',name,'before',actual,flush=True)
  for i,v in expected.items():
   if actual.get(i) is None or abs(actual[i]-v)>8:raise RuntimeError(f'{name} state mismatch {actual} expected {expected}')
  while pub.get_subscription_count()<1:rclpy.spin_once(n,timeout_sec=.2)
  msg=ServosPosition();msg.duration=float(duration);msg.position_unit='pulse'
  for i in ids:
   s=ServoPosition();s.id=i;s.position=float(target[i]);msg.position.append(s)
  pub.publish(msg);print('stage',name,'sent',target,'ids',ids,flush=True);spin(duration+1.5)
  after={i:states.get(i) for i in range(1,7)};print('stage',name,'after',after,flush=True)
  for i,v in target.items():
   if after.get(i) is None or abs(after[i]-v)>8:raise RuntimeError(f'{name} feedback mismatch {after} target {target}')
 print('FUSED_CYCLE_COMPLETE: placed, released, then home',flush=True)
finally:n.destroy_node();rclpy.shutdown()
'''
inner=INNER.replace('__STAGES__',repr(STAGES));payload=base64.b64encode(inner.encode()).decode()
remote=('docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc '+repr("export ROS_DOMAIN_ID=100;source /opt/ros/humble/setup.zsh;source /home/ubuntu/ros2_ws/install/setup.zsh;printf %s "+payload+"|base64 -d>/tmp/execute_returned_cube_fused_id2_625.py;python3 /tmp/execute_returned_cube_fused_id2_625.py"))
env=dict(os.environ,SSHPASS=ARM_SSH_PASSWORD);r=subprocess.run(['sshpass','-e','ssh','-T','-o','StrictHostKeyChecking=no','-o','ConnectTimeout=10',ROBOT_SSH_TARGET,remote],env=env,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=300);print(r.stdout,end='');raise SystemExit(r.returncode)
