#!/usr/bin/env python3
"""Read-only exact-high FK scan for cube edge alignment."""
import base64,csv,os,subprocess,sys
from pathlib import Path
HERE=Path(__file__).resolve().parent;REMOTE='/tmp/scan_cube_edge_id2_exact_high.py';LOG=HERE/'scan_cube_edge_id2_exact_high.log';CSV=HERE/'scan_cube_edge_id2_exact_high.csv'
if os.environ.get('CUBE_EDGE_FK_INNER')!='1':
 from command_config import ARM_SSH_PASSWORD,ROBOT_SSH_TARGET
 payload=base64.b64encode(Path(__file__).read_bytes()).decode()
 remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
  "'export ROS_DOMAIN_ID=100;export need_compile=False;export CAMERA_TYPE=aurora;export CHASSIS_TYPE=None;"
  "source /opt/ros/humble/setup.zsh;source /home/ubuntu/ros2_ws/install/setup.zsh;"
  f"printf %s {payload}|base64 -d>{REMOTE};CUBE_EDGE_FK_INNER=1 python3 {REMOTE};"
  "rc=$?;printf __CSV_BEGIN__;base64 /tmp/scan_cube_edge_id2_exact_high.csv;printf __CSV_END__;exit $rc'")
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
BASE=[481,568,938,286];IDS=list(range(400,721,10))
def R(q):
 x,y,z,w=q.x,q.y,q.z,q.w
 return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
rclpy.init();n=rclpy.create_node('scan_cube_edge_id2_exact_high_read_only');c=n.create_client(SetJointValue,'/kinematics/set_joint_value_target');rows=[]
try:
 if not c.wait_for_service(timeout_sec=5):raise RuntimeError('FK unavailable')
 for id2 in IDS:
  q=SetJointValue.Request();q.joint_value=[float(v) for v in BASE+[id2]];f=c.call_async(q);rclpy.spin_until_future_complete(n,f,timeout_sec=10)
  if not f.done() or f.result() is None or not f.result().solution:continue
  M=R(f.result().pose.orientation);row={'id2':id2}
  for name,v in zip(('approach','opening','tool'),M.T):row.update({f'{name}_{a}':float(v[i]) for i,a in enumerate('xyz')})
  rows.append(row);print(id2,'opening',np.round(M[:,1],5).tolist(),flush=True)
 with open('/tmp/scan_cube_edge_id2_exact_high.csv','w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
 print('Safety: no /servo_controller message sent.')
finally:n.destroy_node();rclpy.shutdown()
