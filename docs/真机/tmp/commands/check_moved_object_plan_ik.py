#!/usr/bin/env python3
"""只读：移动后木块局部计划严格IK检查。不发布servo。"""
import base64, json, os, re, subprocess, sys
from pathlib import Path
SCRIPT_DIR=Path(__file__).resolve().parent
PLAN=Path('/ws/docs/真机/tmp/data/moved_object_local_plan.json')
REMOTE='/tmp/check_moved_object_plan_ik.py'; LOG=SCRIPT_DIR/'check_moved_object_plan_ik.log'
if os.environ.get('MOVED_PLAN_IK_INNER')!='1':
 from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
 payload=base64.b64encode(Path(__file__).read_bytes()).decode(); plan64=base64.b64encode(PLAN.read_bytes()).decode()
 remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
  "'export ROS_DOMAIN_ID=100; export need_compile=False; export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
  "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
  f"printf %s {payload} | base64 -d > {REMOTE}; printf %s {plan64} | base64 -d > /tmp/moved_plan.json; "
  f"MOVED_PLAN_IK_INNER=1 python3 {REMOTE}'")
 env=os.environ.copy();env['SSHPASS']=ARM_SSH_PASSWORD
 cmd=['sshpass','-e','ssh','-o','StrictHostKeyChecking=no','-o','ConnectTimeout=10',ROBOT_SSH_TARGET,remote]
 lines=[]
 with subprocess.Popen(cmd,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1) as p:
  assert p.stdout
  for line in p.stdout: print(line,end='',flush=True);lines.append(line)
  rc=p.wait()
 LOG.write_text(''.join(lines));print(f'日志：{LOG}');raise SystemExit(rc)

def ik(pos,pitch=40.):
 req=("{position: [%0.8f, %0.8f, %0.8f], pitch: %0.8f, pitch_range: [%0.8f, %0.8f], resolution: 0.5, duration: 2.0}"%(*pos,pitch,pitch,pitch))
 r=subprocess.run(['timeout','20','ros2','service','call','/kinematics/set_pose_target','kinematics_msgs/srv/SetRobotPose',req],capture_output=True,text=True)
 out=r.stdout+'\n'+r.stderr;pm=re.search(r'pulse=\[([^\]]*)\]',out);rm=re.search(r'rpy=\[([^\]]*)\]',out)
 if not pm or not rm:return [],[],'REJECT'
 p=[int(float(x.strip())) for x in pm.group(1).split(',') if x.strip()]; q=[float(x.strip()) for x in rm.group(1).split(',') if x.strip()]
 return p,q,'IK_OK' if len(p)==5 and len(q)>1 and abs(q[1]-pitch)<=1 else 'PITCH_REJECT'

def main():
 d=json.load(open('/tmp/moved_plan.json'))
 print('READ-ONLY moved object plan IK');print('No /servo_controller message will be published.')
 for key in ('pregrasp_80mm_m','pregrasp_50mm_m','new_center_target_m'):
  p,q,s=ik(d[key]);print(key,d[key],s,'pulse=',p,'rpy=',q)
 print('Safety: no servo command was sent.')
if __name__=='__main__':main()
