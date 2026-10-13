#!/usr/bin/env python3
"""从home移动到移动后木块的实验高位pregrasp。

起点：ID6~2=[500,600,825,110,500], ID1=300。
目标：ID6~2=[494,497,823,284,502]，严格IK对应
position=[0.229043,-0.004914,0.106103], pitch=40°。
只发送ID6~ID2；不下降到抓取中心，不闭合，不回home。
"""
import base64, os, subprocess, sys, time
from pathlib import Path
SCRIPT_DIR=Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:sys.path.insert(0,str(SCRIPT_DIR))
REMOTE='/tmp/move_moved_object_high_pregrasp.py';LOG=SCRIPT_DIR/'move_moved_object_high_pregrasp.log'
HOME={6:500,5:600,4:825,3:110,2:500};TARGET={6:494,5:497,4:823,3:284,2:502}
if os.environ.get('MOVED_HIGH_INNER')!='1':
 from command_config import ARM_SSH_PASSWORD,ROBOT_SSH_TARGET
 payload=base64.b64encode(Path(__file__).read_bytes()).decode()
 remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
  "'export ROS_DOMAIN_ID=100; export need_compile=False; export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
  "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
  f"printf %s {payload} | base64 -d > {REMOTE}; MOVED_HIGH_INNER=1 python3 {REMOTE}'")
 env=os.environ.copy();env['SSHPASS']=ARM_SSH_PASSWORD
 cmd=['sshpass','-e','ssh','-o','StrictHostKeyChecking=no','-o','ConnectTimeout=10',ROBOT_SSH_TARGET,remote]
 print(f'连接 {ROBOT_SSH_TARGET} / ArmPiUltra',flush=True);print('移动到新木块实验高位pregrasp；不下降、不闭合。',flush=True)
 lines=[]
 with subprocess.Popen(cmd,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1) as p:
  assert p.stdout
  for line in p.stdout:print(line,end='',flush=True);lines.append(line)
  rc=p.wait()
 LOG.write_text(''.join(lines));print(f'日志：{LOG}');raise SystemExit(rc)
import rclpy
from kinematics_msgs.srv import GetRobotPose
from servo_controller_msgs.msg import ServoPosition,ServosPosition,ServoStateList

def pose(node,c):
 if not c.wait_for_service(timeout_sec=5):raise RuntimeError('FK服务不可用')
 f=c.call_async(GetRobotPose.Request());rclpy.spin_until_future_complete(node,f,timeout_sec=12)
 if not f.done() or f.result() is None:raise RuntimeError('FK超时')
 return f.result().pose

def main():
 rclpy.init();node=rclpy.create_node('move_moved_object_high_pregrasp');fk=node.create_client(GetRobotPose,'/kinematics/get_current_pose');pub=node.create_publisher(ServosPosition,'/servo_controller',1);states={}
 def cb(m):
  for s in m.servo_state:states[int(s.id)]=int(s.position)
 node.create_subscription(ServoStateList,'/controller_manager/servo_states',cb,10)
 try:
  deadline=time.time()+12
  while time.time()<deadline:
   rclpy.spin_once(node,timeout_sec=.2)
   if all(states.get(i) is not None for i in range(1,7)):break
  actual={i:states.get(i) for i in (6,5,4,3,2,1)};print('动作前反馈:',actual,flush=True)
  for sid,e in HOME.items():
   if actual.get(sid) is None or abs(actual[sid]-e)>8:raise RuntimeError(f'ID{sid}不在home：{actual.get(sid)} vs {e}')
  if actual.get(1) is None or abs(actual[1]-300)>8:raise RuntimeError(f'ID1不是张开300：{actual.get(1)}')
  p=pose(node,fk);print(f'动作前FK: x={p.position.x:.6f} y={p.position.y:.6f} z={p.position.z:.6f}',flush=True)
  deadline=time.time()+10
  while pub.get_subscription_count()<1 and time.time()<deadline:rclpy.spin_once(node,timeout_sec=.2)
  if pub.get_subscription_count()<1:raise RuntimeError('/servo_controller无订阅者')
  msg=ServosPosition();msg.duration=7.0;msg.position_unit='pulse'
  for sid in (6,5,4,3,2):
   s=ServoPosition();s.id=sid;s.position=float(TARGET[sid]);msg.position.append(s)
  pub.publish(msg);rclpy.spin_once(node,timeout_sec=.5);print('新高位pregrasp动作已发送；ID1保持300。',flush=True);time.sleep(8)
  for _ in range(8):rclpy.spin_once(node,timeout_sec=.2)
  print('动作后反馈:',{i:states.get(i) for i in (6,5,4,3,2,1)},flush=True)
  p=pose(node,fk);print(f'动作后FK: x={p.position.x:.6f} y={p.position.y:.6f} z={p.position.z:.6f}',flush=True)
  print('保持高位；不下降、不闭合、不回home。',flush=True);return 0
 finally:node.destroy_node();rclpy.shutdown()
if __name__=='__main__':raise SystemExit(main())
