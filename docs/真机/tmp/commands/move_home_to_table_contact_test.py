#!/usr/bin/env python3
"""Home -> known safe pregrasp -> historical table-level test pose.
ID1 stays open (300). No close/lift/home after arrival.
"""
import base64, os, subprocess, sys, time
from pathlib import Path
D=Path(__file__).resolve().parent
if str(D) not in sys.path: sys.path.insert(0,str(D))
REMOTE='/tmp/move_home_to_table_contact_test.py'; LOG=D/'move_home_to_table_contact_test.log'
HOME={6:500,5:600,4:825,3:110,2:500}; PRE={6:540,5:393,4:675,3:240,2:559}; TARGET={6:538,5:365,4:885,3:478,2:513}
if os.environ.get('TABLE_TEST_INNER')!='1':
 from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
 payload=base64.b64encode(Path(__file__).read_bytes()).decode()
 remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
  "'export ROS_DOMAIN_ID=100; source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
  f"printf %s {payload} | base64 -d > {REMOTE}; TABLE_TEST_INNER=1 python3 {REMOTE}'")
 env=os.environ.copy();env['SSHPASS']=ARM_SSH_PASSWORD
 cmd=['sshpass','-e','ssh','-o','StrictHostKeyChecking=no','-o','ConnectTimeout=10',ROBOT_SSH_TARGET,remote]
 lines=[]
 with subprocess.Popen(cmd,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1) as p:
  assert p.stdout
  for line in p.stdout: print(line,end='',flush=True);lines.append(line)
  rc=p.wait()
 LOG.write_text(''.join(lines),encoding='utf-8');print('日志：',LOG);raise SystemExit(rc)
import rclpy
from servo_controller_msgs.msg import ServoPosition,ServosPosition,ServoStateList

def main():
 rclpy.init();n=rclpy.create_node('move_home_to_table_contact_test');pub=n.create_publisher(ServosPosition,'/servo_controller',1);st={}
 def cb(m):
  for s in m.servo_state:st[int(s.id)]=int(s.position)
 n.create_subscription(ServoStateList,'/controller_manager/servo_states',cb,10)
 try:
  for _ in range(30):rclpy.spin_once(n,timeout_sec=.2)
  actual={i:st.get(i) for i in (6,5,4,3,2,1)};print('动作前反馈:',actual)
  for sid,v in HOME.items():
   if actual.get(sid) is None or abs(actual[sid]-v)>8:raise RuntimeError(f'ID{sid}不在home，拒绝动作: {actual.get(sid)}')
  if actual.get(1) is None or abs(actual[1]-300)>8:raise RuntimeError(f'ID1未张开300: {actual.get(1)}')
  while pub.get_subscription_count()<1: rclpy.spin_once(n,timeout_sec=.2)
  def move(label,pose,duration):
   msg=ServosPosition();msg.duration=float(duration);msg.position_unit='pulse'
   for sid in (6,5,4,3,2):
    x=ServoPosition();x.id=sid;x.position=float(pose[sid]);msg.position.append(x)
   pub.publish(msg);print(label,'已发送:',pose,'ID1保持300',flush=True);time.sleep(duration+1)
   for _ in range(10):rclpy.spin_once(n,timeout_sec=.2)
   print(label,'反馈:',{i:st.get(i) for i in (6,5,4,3,2,1)},flush=True)
  move('pregrasp',PRE,7)
  if any(st.get(i) is None or abs(st[i]-PRE[i])>8 for i in PRE):raise RuntimeError('pregrasp反馈异常，拒绝下降')
  move('桌面接触测试位',TARGET,8)
  if any(st.get(i) is None or abs(st[i]-TARGET[i])>8 for i in TARGET):raise RuntimeError('目标反馈异常')
  print('已到测试位；ID1=300；不闭合、不抬升、不回home。',flush=True)
 finally:n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
