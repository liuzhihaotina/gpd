#!/usr/bin/env python3
"""高位只做水平修正：当前夹爪前/左各约14mm，移回后/右。

当前预期：ID6~2=[494,497,823,284,502]，ID1=300。
目标严格IK pulse=[478,528,853,283,502]。
只发送ID6~ID2；不下降、不闭合、不回home。
"""
import base64, os, subprocess, sys, time
from pathlib import Path
SCRIPT_DIR=Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path: sys.path.insert(0,str(SCRIPT_DIR))
REMOTE='/tmp/move_moved_object_high_xy_correction.py'
LOG=SCRIPT_DIR/'move_moved_object_high_xy_correction.log'
EXPECTED={6:494,5:497,4:823,3:284,2:502}
TARGET={6:478,5:528,4:853,3:283,2:502}
if os.environ.get('MOVED_XY_INNER')!='1':
 from command_config import ARM_SSH_PASSWORD,ROBOT_SSH_TARGET
 payload=base64.b64encode(Path(__file__).read_bytes()).decode()
 remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
  "'export ROS_DOMAIN_ID=100; export need_compile=False; export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
  "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
  f"printf %s {payload} | base64 -d > {REMOTE}; MOVED_XY_INNER=1 python3 {REMOTE}'")
 env=os.environ.copy();env['SSHPASS']=ARM_SSH_PASSWORD
 cmd=['sshpass','-e','ssh','-o','StrictHostKeyChecking=no','-o','ConnectTimeout=10',ROBOT_SSH_TARGET,remote]
 lines=[]
 with subprocess.Popen(cmd,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1) as p:
  assert p.stdout
  for line in p.stdout: print(line,end='',flush=True);lines.append(line)
  rc=p.wait()
 LOG.write_text(''.join(lines),encoding='utf-8');print(f'日志：{LOG}');raise SystemExit(rc)
import rclpy
from servo_controller_msgs.msg import ServoPosition,ServosPosition,ServoStateList

def main():
 rclpy.init();node=rclpy.create_node('move_moved_object_high_xy_correction');pub=node.create_publisher(ServosPosition,'/servo_controller',1);states={}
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
   if actual.get(sid) is None or abs(actual[sid]-e)>8:raise RuntimeError(f'ID{sid}状态异常：{actual.get(sid)} vs {e}；拒绝水平修正')
  if actual.get(1) is None or abs(actual[1]-300)>8:raise RuntimeError(f'ID1不是张开300：{actual.get(1)}')
  deadline=time.time()+10
  while pub.get_subscription_count()<1 and time.time()<deadline:rclpy.spin_once(node,timeout_sec=.2)
  if pub.get_subscription_count()<1:raise RuntimeError('/servo_controller无订阅者')
  msg=ServosPosition();msg.duration=6.0;msg.position_unit='pulse'
  for sid in (6,5,4,3,2):
   s=ServoPosition();s.id=sid;s.position=float(TARGET[sid]);msg.position.append(s)
  pub.publish(msg);rclpy.spin_once(node,timeout_sec=.5);print('高位水平修正已发送；ID1保持300。',flush=True);time.sleep(7)
  for _ in range(8):rclpy.spin_once(node,timeout_sec=.2)
  print('动作后反馈:',{i:states.get(i) for i in (6,5,4,3,2,1)},flush=True);print('保持高位；不下降、不闭合、不回home。',flush=True);return 0
 finally:node.destroy_node();rclpy.shutdown()
if __name__=='__main__':raise SystemExit(main())
