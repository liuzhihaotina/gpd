#!/usr/bin/env python3
"""Authorized cleanup: candidate pregrasp -> home. ID1 stays open."""
import base64, os, subprocess, sys, time
from pathlib import Path
D=Path(__file__).resolve().parent
if str(D) not in sys.path: sys.path.insert(0,str(D))
REMOTE='/tmp/move_pregrasp_to_home_safe.py'; LOG=D/'move_pregrasp_to_home_safe.log'
START={6:491,5:378,4:606,3:165,2:500}; HOME={6:500,5:600,4:825,3:110,2:500}
if os.environ.get('PREGRASP_HOME_INNER')!='1':
 from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
 payload=base64.b64encode(Path(__file__).read_bytes()).decode()
 remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
  "'export ROS_DOMAIN_ID=100; source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
  f"printf %s {payload} | base64 -d > {REMOTE}; PREGRASP_HOME_INNER=1 python3 {REMOTE}'")
 env=os.environ.copy(); env['SSHPASS']=ARM_SSH_PASSWORD
 cmd=['sshpass','-e','ssh','-T','-o','StrictHostKeyChecking=no','-o','ConnectTimeout=10',ROBOT_SSH_TARGET,remote]
 lines=[]
 with subprocess.Popen(cmd,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1) as p:
  assert p.stdout is not None
  for line in p.stdout: print(line,end='',flush=True); lines.append(line)
  rc=p.wait()
 LOG.write_text(''.join(lines),encoding='utf-8'); print(f'日志：{LOG}'); raise SystemExit(rc)
import rclpy
from servo_controller_msgs.msg import ServoPosition,ServosPosition,ServoStateList
rclpy.init(); n=rclpy.create_node('move_pregrasp_to_home_safe'); pub=n.create_publisher(ServosPosition,'/servo_controller',1); st={}
def cb(m):
 for s in m.servo_state: st[int(s.id)]=int(s.position)
n.create_subscription(ServoStateList,'/controller_manager/servo_states',cb,10)
def spin(k=30):
 for _ in range(k): rclpy.spin_once(n,timeout_sec=.2)
try:
 spin(); actual={i:st.get(i) for i in (6,5,4,3,2,1)}; print('动作前反馈:',actual,flush=True)
 for sid,v in START.items():
  if actual.get(sid) is None or abs(actual[sid]-v)>10: raise RuntimeError(f'ID{sid}起点异常: {actual.get(sid)} vs {v}')
 if actual.get(1) is None or abs(actual[1]-300)>10: raise RuntimeError(f'ID1不是300: {actual.get(1)}')
 while pub.get_subscription_count()<1: rclpy.spin_once(n,timeout_sec=.2)
 msg=ServosPosition(); msg.duration=8.; msg.position_unit='pulse'
 for sid in (6,5,4,3,2):
  x=ServoPosition(); x.id=sid; x.position=float(HOME[sid]); msg.position.append(x)
 pub.publish(msg); print('回home已发送，ID1保持300',flush=True); time.sleep(9.5); spin(10)
 got={i:st.get(i) for i in (6,5,4,3,2,1)}; print('动作后反馈:',got,flush=True)
 for sid,v in HOME.items():
  if got.get(sid) is None or abs(got[sid]-v)>10: raise RuntimeError(f'ID{sid}反馈异常: {got.get(sid)} vs {v}')
 print('HOME_REACHED; ID1=300; stop.',flush=True)
finally:
 n.destroy_node(); rclpy.shutdown()
