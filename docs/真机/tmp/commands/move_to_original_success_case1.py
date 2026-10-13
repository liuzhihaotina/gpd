#!/usr/bin/env python3
"""Move from later test pose to original documented successful grasp pose.

Path: later pose -> later pregrasp -> home -> case1 lift waypoint -> case1 grasp.
ID1 remains open. No close/lift/home after final arrival.
"""
import base64, os, subprocess, sys, time
from pathlib import Path
D=Path(__file__).resolve().parent
if str(D) not in sys.path:sys.path.insert(0,str(D))
REMOTE='/tmp/move_to_original_success_case1.py';LOG=D/'move_to_original_success_case1.log'
START={6:538,5:365,4:885,3:478,2:513}
LATER_PRE={6:540,5:393,4:675,3:240,2:559}
HOME={6:500,5:600,4:825,3:110,2:500}
CASE1_LIFT={6:508,5:600,4:825,3:300,2:504}
CASE1={6:508,5:468,4:1000,3:445,2:504}
if os.environ.get('ORIGINAL_CASE1_INNER')!='1':
 from command_config import ARM_SSH_PASSWORD,ROBOT_SSH_TARGET
 payload=base64.b64encode(Path(__file__).read_bytes()).decode()
 remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
  "'export ROS_DOMAIN_ID=100; source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
  f"printf %s {payload} | base64 -d > {REMOTE}; ORIGINAL_CASE1_INNER=1 python3 {REMOTE}'")
 env=os.environ.copy();env['SSHPASS']=ARM_SSH_PASSWORD
 cmd=['sshpass','-e','ssh','-o','StrictHostKeyChecking=no','-o','ConnectTimeout=10',ROBOT_SSH_TARGET,remote]
 lines=[]
 with subprocess.Popen(cmd,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1) as p:
  assert p.stdout
  for line in p.stdout:print(line,end='',flush=True);lines.append(line)
  rc=p.wait()
 LOG.write_text(''.join(lines),encoding='utf-8');print(f'日志：{LOG}');raise SystemExit(rc)
import rclpy
from kinematics_msgs.srv import GetRobotPose
from servo_controller_msgs.msg import ServoPosition,ServosPosition,ServoStateList

def main():
 rclpy.init();n=rclpy.create_node('move_to_original_success_case1');pub=n.create_publisher(ServosPosition,'/servo_controller',1);fk=n.create_client(GetRobotPose,'/kinematics/get_current_pose');st={}
 def cb(m):
  for s in m.servo_state:st[int(s.id)]=int(s.position)
 n.create_subscription(ServoStateList,'/controller_manager/servo_states',cb,10)
 def spin_states():
  for _ in range(30):rclpy.spin_once(n,timeout_sec=.2)
 def pose():
  if not fk.wait_for_service(timeout_sec=5):raise RuntimeError('FK服务不可用')
  f=fk.call_async(GetRobotPose.Request());rclpy.spin_until_future_complete(n,f,timeout_sec=12)
  if not f.done() or f.result() is None:raise RuntimeError('FK超时')
  p=f.result().pose.position;return [p.x,p.y,p.z]
 def move(label,target,duration):
  msg=ServosPosition();msg.duration=float(duration);msg.position_unit='pulse'
  for sid in (6,5,4,3,2):
   x=ServoPosition();x.id=sid;x.position=float(target[sid]);msg.position.append(x)
  pub.publish(msg);print(label,'发送:',[target[i] for i in (6,5,4,3,2)],'ID1不发送',flush=True);time.sleep(duration+1);spin_states()
  got={i:st.get(i) for i in (6,5,4,3,2,1)};print(label,'反馈:',got,flush=True)
  for sid,v in target.items():
   if got.get(sid) is None or abs(got[sid]-v)>8:raise RuntimeError(f'{label} ID{sid}反馈异常: {got.get(sid)} vs {v}')
 try:
  spin_states();actual={i:st.get(i) for i in (6,5,4,3,2,1)};print('动作前反馈:',actual,flush=True)
  for sid,v in START.items():
   if actual.get(sid) is None or abs(actual[sid]-v)>8:raise RuntimeError(f'起点不符 ID{sid}: {actual.get(sid)} vs {v}')
  if actual.get(1) is None or abs(actual[1]-300)>8:raise RuntimeError(f'ID1未张开: {actual.get(1)}')
  deadline=time.time()+10
  while pub.get_subscription_count()<1 and time.time()<deadline:rclpy.spin_once(n,timeout_sec=.2)
  if pub.get_subscription_count()<1:raise RuntimeError('/servo_controller无订阅者')
  move('抬到后期pregrasp',LATER_PRE,7)
  move('回home',HOME,7)
  move('案例1历史抬升位',CASE1_LIFT,7)
  move('案例1原始成功抓取位',CASE1,8)
  print('最终FK:',[round(v,6) for v in pose()],flush=True)
  print('已停在案例1原始成功抓取位；ID1=300；不闭合、不抬升、不回home。',flush=True)
 finally:n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
