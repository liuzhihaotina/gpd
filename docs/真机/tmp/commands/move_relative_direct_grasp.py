#!/usr/bin/env python3
"""从相对位移高位直接到新木块计算抓取位。

起点 ID6~2=[492,495,801,264,502]，ID1=300。
目标 ID6~2=[490,437,994,515,513]。
只发送手臂关节；夹爪保持张开；不闭合、不抬升、不回home。
"""
import base64,os,subprocess,sys,time
from pathlib import Path
D=Path(__file__).resolve().parent
if str(D) not in sys.path:sys.path.insert(0,str(D))
REMOTE='/tmp/move_relative_direct_grasp.py';LOG=D/'move_relative_direct_grasp.log'
EXPECTED={6:492,5:495,4:801,3:264,2:502};TARGET={6:490,5:437,4:994,3:515,2:513}
if os.environ.get('RELATIVE_DIRECT_GRASP_INNER')!='1':
 from command_config import ARM_SSH_PASSWORD,ROBOT_SSH_TARGET
 payload=base64.b64encode(Path(__file__).read_bytes()).decode()
 remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
  "'export ROS_DOMAIN_ID=100; export need_compile=False; export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
  "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
  f"printf %s {payload} | base64 -d > {REMOTE}; RELATIVE_DIRECT_GRASP_INNER=1 python3 {REMOTE}'")
 env=os.environ.copy();env['SSHPASS']=ARM_SSH_PASSWORD
 cmd=['sshpass','-e','ssh','-o','StrictHostKeyChecking=no','-o','ConnectTimeout=10',ROBOT_SSH_TARGET,remote]
 print(f'连接 {ROBOT_SSH_TARGET} / ArmPiUltra',flush=True);print('直接移动到计算抓取位；ID1保持300；不闭合。',flush=True)
 lines=[]
 with subprocess.Popen(cmd,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1) as p:
  assert p.stdout
  for line in p.stdout:print(line,end='',flush=True);lines.append(line)
  rc=p.wait()
 LOG.write_text(''.join(lines),encoding='utf-8');print(f'日志：{LOG}');raise SystemExit(rc)
import rclpy
from kinematics_msgs.srv import GetRobotPose
from servo_controller_msgs.msg import ServoPosition,ServosPosition,ServoStateList

def get_pose(node,client):
 if not client.wait_for_service(timeout_sec=5):raise RuntimeError('FK服务不可用')
 f=client.call_async(GetRobotPose.Request());rclpy.spin_until_future_complete(node,f,timeout_sec=12)
 if not f.done() or f.result() is None:raise RuntimeError('FK超时')
 return f.result().pose

def main():
 rclpy.init();node=rclpy.create_node('move_relative_direct_grasp');fk=node.create_client(GetRobotPose,'/kinematics/get_current_pose');pub=node.create_publisher(ServosPosition,'/servo_controller',1);states={}
 def cb(m):
  for s in m.servo_state:states[int(s.id)]=int(s.position)
 node.create_subscription(ServoStateList,'/controller_manager/servo_states',cb,10)
 try:
  deadline=time.time()+12
  while time.time()<deadline:
   rclpy.spin_once(node,timeout_sec=.2)
   if all(states.get(i) is not None for i in range(1,7)):break
  actual={i:states.get(i) for i in (6,5,4,3,2,1)};print('动作前反馈:',actual,flush=True)
  for sid,e in EXPECTED.items():
   if actual.get(sid) is None or abs(actual[sid]-e)>8:raise RuntimeError(f'ID{sid}状态异常：{actual.get(sid)} vs {e}；拒绝直达抓取位')
  if actual.get(1) is None or abs(actual[1]-300)>8:raise RuntimeError(f'ID1不是张开300：{actual.get(1)}')
  p=get_pose(node,fk);print(f'动作前FK: x={p.position.x:.6f} y={p.position.y:.6f} z={p.position.z:.6f}',flush=True)
  deadline=time.time()+10
  while pub.get_subscription_count()<1 and time.time()<deadline:rclpy.spin_once(node,timeout_sec=.2)
  if pub.get_subscription_count()<1:raise RuntimeError('/servo_controller无订阅者')
  msg=ServosPosition();msg.duration=10.0;msg.position_unit='pulse'
  for sid in (6,5,4,3,2):
   s=ServoPosition();s.id=sid;s.position=float(TARGET[sid]);msg.position.append(s)
  pub.publish(msg);rclpy.spin_once(node,timeout_sec=.5);print('直达抓取位动作已发送；ID1保持300。',flush=True);time.sleep(11)
  for _ in range(8):rclpy.spin_once(node,timeout_sec=.2)
  print('动作后反馈:',{i:states.get(i) for i in (6,5,4,3,2,1)},flush=True)
  p=get_pose(node,fk);print(f'动作后FK: x={p.position.x:.6f} y={p.position.y:.6f} z={p.position.z:.6f}',flush=True)
  print('保持抓取高度；不闭合、不抬升、不回home。',flush=True);return 0
 finally:node.destroy_node();rclpy.shutdown()
if __name__=='__main__':raise SystemExit(main())
