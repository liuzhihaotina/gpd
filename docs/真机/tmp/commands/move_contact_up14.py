#!/usr/bin/env python3
"""Move contact pose upward 14 mm in Cartesian FK while preserving orientation."""
import base64,os,subprocess,sys,time
from pathlib import Path
D=Path(__file__).resolve().parent
if str(D) not in sys.path:sys.path.insert(0,str(D))
REMOTE='/tmp/move_contact_up14.py';LOG=D/'move_contact_up14.log'
START={6:450,5:365,4:798,3:260,2:502};TARGET={6:450,5:371,4:773,3:229,2:502}
if os.environ.get('CONTACT_UP14_INNER')!='1':
 from command_config import ARM_SSH_PASSWORD,ROBOT_SSH_TARGET
 payload=base64.b64encode(Path(__file__).read_bytes()).decode()
 remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
 "'export ROS_DOMAIN_ID=100; source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
 f"printf %s {payload} | base64 -d > {REMOTE}; CONTACT_UP14_INNER=1 python3 {REMOTE}'")
 env=os.environ.copy();env['SSHPASS']=ARM_SSH_PASSWORD
 cmd=['sshpass','-e','ssh','-o','StrictHostKeyChecking=no','-o','ConnectTimeout=10',ROBOT_SSH_TARGET,remote];lines=[]
 with subprocess.Popen(cmd,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1) as p:
  assert p.stdout
  for line in p.stdout:print(line,end='',flush=True);lines.append(line)
  rc=p.wait()
 LOG.write_text(''.join(lines),encoding='utf-8');print(f'日志：{LOG}');raise SystemExit(rc)
import rclpy
from kinematics_msgs.srv import GetRobotPose
from servo_controller_msgs.msg import ServoPosition,ServosPosition,ServoStateList

def main():
 rclpy.init();n=rclpy.create_node('move_contact_up14');pub=n.create_publisher(ServosPosition,'/servo_controller',1);fk=n.create_client(GetRobotPose,'/kinematics/get_current_pose');st={}
 def cb(m):
  for s in m.servo_state:st[int(s.id)]=int(s.position)
 n.create_subscription(ServoStateList,'/controller_manager/servo_states',cb,10)
 def spin():
  for _ in range(30):rclpy.spin_once(n,timeout_sec=.2)
 def pose():
  if not fk.wait_for_service(timeout_sec=5):raise RuntimeError('FK服务不可用')
  f=fk.call_async(GetRobotPose.Request());rclpy.spin_until_future_complete(n,f,timeout_sec=12)
  if not f.done() or f.result() is None:raise RuntimeError('FK超时')
  return f.result().pose
 try:
  spin();actual={i:st.get(i) for i in (6,5,4,3,2,1)};print('动作前反馈:',actual,flush=True)
  for sid,v in START.items():
   if actual.get(sid) is None or abs(actual[sid]-v)>8:raise RuntimeError(f'ID{sid}接触起点不符: {actual.get(sid)} vs {v}')
  if actual.get(1) is None or abs(actual[1]-300)>8:raise RuntimeError(f'ID1未张开300: {actual.get(1)}')
  before=pose();print(f'动作前FK: x={before.position.x:.6f} y={before.position.y:.6f} z={before.position.z:.6f}',flush=True)
  deadline=time.time()+10
  while pub.get_subscription_count()<1 and time.time()<deadline:rclpy.spin_once(n,timeout_sec=.2)
  if pub.get_subscription_count()<1:raise RuntimeError('/servo_controller无订阅者')
  msg=ServosPosition();msg.duration=5.;msg.position_unit='pulse'
  for sid in (6,5,4,3,2):
   item=ServoPosition();item.id=sid;item.position=float(TARGET[sid]);msg.position.append(item)
  pub.publish(msg);print('笛卡尔目标+14mm动作已发送；ID1保持300。',flush=True);time.sleep(6);spin()
  got={i:st.get(i) for i in (6,5,4,3,2,1)};print('动作后反馈:',got,flush=True)
  for sid,v in TARGET.items():
   if got.get(sid) is None or abs(got[sid]-v)>8:raise RuntimeError(f'ID{sid}反馈异常: {got.get(sid)} vs {v}')
  after=pose();print(f'动作后FK: x={after.position.x:.6f} y={after.position.y:.6f} z={after.position.z:.6f}',flush=True)
  print(f'FK变化: dx={(after.position.x-before.position.x)*1000:.3f}mm dy={(after.position.y-before.position.y)*1000:.3f}mm dz={(after.position.z-before.position.z)*1000:.3f}mm',flush=True)
  print('保持+14mm位；不闭合、不回home。',flush=True)
 finally:n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
