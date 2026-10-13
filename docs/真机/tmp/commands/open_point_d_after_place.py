#!/usr/bin/env python3
import base64,os,subprocess,sys,time
from pathlib import Path
D=Path(__file__).resolve().parent
if str(D) not in sys.path:sys.path.insert(0,str(D))
REMOTE='/tmp/open_point_d_after_place.py';LOG=D/'open_point_d_after_place.log'
EXPECTED={6:628,5:372,4:785,3:307,2:698}
if os.environ.get('OPEN_POINT_D_AFTER_PLACE_INNER')!='1':
 from command_config import ARM_SSH_PASSWORD,ROBOT_SSH_TARGET
 payload=base64.b64encode(Path(__file__).read_bytes()).decode()
 remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
 "'export ROS_DOMAIN_ID=100; source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
 f"printf %s {payload} | base64 -d > {REMOTE}; OPEN_POINT_D_AFTER_PLACE_INNER=1 python3 {REMOTE}'")
 env=os.environ.copy();env['SSHPASS']=ARM_SSH_PASSWORD
 cmd=['sshpass','-e','ssh','-o','StrictHostKeyChecking=no','-o','ConnectTimeout=10',ROBOT_SSH_TARGET,remote];lines=[]
 with subprocess.Popen(cmd,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1) as p:
  assert p.stdout
  for line in p.stdout:print(line,end='',flush=True);lines.append(line)
  rc=p.wait()
 LOG.write_text(''.join(lines),encoding='utf-8');print(f'日志：{LOG}');raise SystemExit(rc)
import rclpy
from servo_controller_msgs.msg import ServoPosition,ServosPosition,ServoStateList
rclpy.init();n=rclpy.create_node('open_point_d_after_place');pub=n.create_publisher(ServosPosition,'/servo_controller',1);st={}
def cb(m):
 for s in m.servo_state:st[int(s.id)]=int(s.position)
n.create_subscription(ServoStateList,'/controller_manager/servo_states',cb,10)
try:
 for _ in range(30):rclpy.spin_once(n,timeout_sec=.2)
 actual={i:st.get(i) for i in (6,5,4,3,2,1)};print('闭合前反馈:',actual,flush=True)
 for sid,v in EXPECTED.items():
  if actual.get(sid) is None or abs(actual[sid]-v)>8:raise RuntimeError(f'ID{sid}起点不符: {actual.get(sid)} vs {v}')
 if actual.get(1) is None or abs(actual[1]-550)>8:raise RuntimeError(f'ID1不是550: {actual.get(1)}')
 deadline=time.time()+10
 while pub.get_subscription_count()<1 and time.time()<deadline:rclpy.spin_once(n,timeout_sec=.2)
 if pub.get_subscription_count()<1:raise RuntimeError('/servo_controller无订阅者')
 msg=ServosPosition();msg.duration=2.;msg.position_unit='pulse';item=ServoPosition();item.id=1;item.position=300.;msg.position.append(item)
 pub.publish(msg);print('仅发送ID1=300；ID2~ID6未发送。',flush=True);time.sleep(3)
 for _ in range(10):rclpy.spin_once(n,timeout_sec=.2)
 print('闭合后反馈:',{i:st.get(i) for i in (6,5,4,3,2,1)},flush=True)
 print('保持D点试闭合位；不抬升、不回home。',flush=True)
finally:n.destroy_node();rclpy.shutdown()
