#!/usr/bin/env python3
"""Read-only ID2 solve for current D435i cube edge observation.

Current observation arm pose: ID6..ID3 = [500,620,785,50].
Object edge groups from current RGB-D top-face fit: 31.29 and 121.59 deg
in base XY. For each selected edge, gripper opening axis should be normal
to that edge. Uses FK only; never publishes servo commands.
"""
import base64,csv,math,os,subprocess
from pathlib import Path
HERE=Path(__file__).resolve().parent;REMOTE='/tmp/scan_current_cube_edge_id2.py';LOG=HERE/'scan_current_cube_edge_id2.log';CSV=HERE/'scan_current_cube_edge_id2.csv'
if os.environ.get('CURRENT_CUBE_EDGE_INNER')!='1':
 from command_config import ARM_SSH_PASSWORD,ROBOT_SSH_TARGET
 payload=base64.b64encode(Path(__file__).read_bytes()).decode()
 remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
  "'export ROS_DOMAIN_ID=100;export need_compile=False;export CAMERA_TYPE=aurora;export CHASSIS_TYPE=None;"
  "source /opt/ros/humble/setup.zsh;source /home/ubuntu/ros2_ws/install/setup.zsh;"
  f"printf %s {payload}|base64 -d>{REMOTE};CURRENT_CUBE_EDGE_INNER=1 python3 {REMOTE};"
  "rc=$?;printf __CSV_BEGIN__;base64 /tmp/scan_current_cube_edge_id2.csv;printf __CSV_END__;exit $rc'")
 env=os.environ.copy();env['SSHPASS']=ARM_SSH_PASSWORD;cmd=['sshpass','-e','ssh','-o','StrictHostKeyChecking=no','-o','ConnectTimeout=10',ROBOT_SSH_TARGET,remote];lines=[]
 with subprocess.Popen(cmd,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1) as p:
  assert p.stdout is not None
  for line in p.stdout:print(line,end='',flush=True);lines.append(line)
  rc=p.wait()
 text=''.join(lines);LOG.write_text(text,encoding='utf-8');a=text.find('__CSV_BEGIN__')+len('__CSV_BEGIN__');b=text.find('__CSV_END__',a)
 if a>=len('__CSV_BEGIN__') and b>=a:CSV.write_bytes(base64.b64decode(''.join(text[a:b].split())));print('CSV:',CSV)
 print('LOG:',LOG);raise SystemExit(rc)
import csv,math,numpy as np,rclpy
from kinematics_msgs.srv import SetJointValue
BASE=[500,620,785,50];IDS=list(range(350,721,5));EDGE_ANGLES=[31.29,121.59]
def R(q):
 x,y,z,w=q.x,q.y,q.z,q.w
 return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
def axis_angle(v):return math.degrees(math.atan2(v[1],v[0]))%180
def angle_err(a,b):return abs((a-b+90)%180-90)
rclpy.init();n=rclpy.create_node('scan_current_cube_edge_id2_read_only');c=n.create_client(SetJointValue,'/kinematics/set_joint_value_target');rows=[]
try:
 if not c.wait_for_service(timeout_sec=5):raise RuntimeError('FK unavailable')
 for id2 in IDS:
  req=SetJointValue.Request();req.joint_value=[float(v) for v in BASE+[id2]];f=c.call_async(req);rclpy.spin_until_future_complete(n,f,timeout_sec=10)
  if not f.done() or f.result() is None or not f.result().solution:continue
  M=R(f.result().pose.orientation);o=M[:,1];app=M[:,0];row={'id2':id2,'opening_x':o[0],'opening_y':o[1],'opening_z':o[2],'approach_x':app[0],'approach_y':app[1],'approach_z':app[2]}
  for edge in EDGE_ANGLES:
   e=np.array([math.cos(math.radians(edge)),math.sin(math.radians(edge)),0.0]);target=np.array([-e[1],e[0],0.0]);target-=app*(target@app);target/=np.linalg.norm(target);row[f'edge_{edge}_target_x']=target[0];row[f'edge_{edge}_target_y']=target[1];row[f'edge_{edge}_target_z']=target[2];row[f'edge_{edge}_error_deg']=math.degrees(math.acos(np.clip(abs(o@target),-1,1)))
  rows.append(row)
 with open('/tmp/scan_current_cube_edge_id2.csv','w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
 for edge in EDGE_ANGLES:
  key=f'edge_{edge}_error_deg';best=min(rows,key=lambda r:float(r[key]));print('edge',edge,'best ID2',best['id2'],'error_deg',best[key],flush=True)
 print('Safety: no /servo_controller message sent.',flush=True)
finally:n.destroy_node();rclpy.shutdown()
