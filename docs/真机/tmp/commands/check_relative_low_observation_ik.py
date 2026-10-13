#!/usr/bin/env python3
"""只读检查移动物体中心上方30mm的低位观测点IK。
不发布servo。
"""
import base64,os,re,subprocess,sys
from pathlib import Path
D=Path(__file__).resolve().parent
if str(D) not in sys.path:sys.path.insert(0,str(D))
REMOTE='/tmp/check_relative_low_observation_ik.py';LOG=D/'check_relative_low_observation_ik.log'
TARGET=[0.228307,-0.009505,0.043312];PITCH=40.
if os.environ.get('CHECK_REL_LOW_INNER')!='1':
 from command_config import ARM_SSH_PASSWORD,ROBOT_SSH_TARGET
 payload=base64.b64encode(Path(__file__).read_bytes()).decode()
 remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
  "'export ROS_DOMAIN_ID=100; export need_compile=False; export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
  "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
  f"printf %s {payload} | base64 -d > {REMOTE}; CHECK_REL_LOW_INNER=1 python3 {REMOTE}'")
 env=os.environ.copy();env['SSHPASS']=ARM_SSH_PASSWORD
 cmd=['sshpass','-e','ssh','-o','StrictHostKeyChecking=no','-o','ConnectTimeout=10',ROBOT_SSH_TARGET,remote]
 lines=[]
 with subprocess.Popen(cmd,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1) as p:
  assert p.stdout
  for line in p.stdout:print(line,end='',flush=True);lines.append(line)
  rc=p.wait()
 LOG.write_text(''.join(lines));print(f'日志：{LOG}');raise SystemExit(rc)
req=("{position: [%0.8f, %0.8f, %0.8f], pitch: 40.0, pitch_range: [40.0, 40.0], resolution: 0.5, duration: 5.0}"%tuple(TARGET))
r=subprocess.run(['timeout','20','ros2','service','call','/kinematics/set_pose_target','kinematics_msgs/srv/SetRobotPose',req],capture_output=True,text=True);out=r.stdout+'\n'+r.stderr
pm=re.search(r'pulse=\[([^\]]*)\]',out);rm=re.search(r'rpy=\[([^\]]*)\]',out)
print('READ-ONLY low observation IK');print('target=',TARGET)
if not pm or not rm:print('IK_REJECT');print(out[-2000:]);raise SystemExit(2)
p=[int(float(x.strip())) for x in pm.group(1).split(',') if x.strip()];q=[float(x.strip()) for x in rm.group(1).split(',') if x.strip()]
print('IK_OK' if len(p)==5 and len(q)>1 and abs(q[1]-40)<=1 else 'PITCH_REJECT','pulse=',p,'rpy=',q)
print('Safety: no servo command was sent.')
