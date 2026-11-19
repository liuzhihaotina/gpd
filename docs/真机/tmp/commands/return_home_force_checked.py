#!/usr/bin/env python3
"""Return ArmPi to verified home after a read-only camera-view scan."""
import base64, os, subprocess, sys, time
from pathlib import Path
D=Path(__file__).resolve().parent
REMOTE='/tmp/return_home_force_checked.py'
if os.environ.get('HOME_RETURN_INNER')!='1':
 from command_config import ARM_SSH_PASSWORD,ROBOT_SSH_TARGET
 payload=base64.b64encode(Path(__file__).read_bytes()).decode()
 remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
         "'export ROS_DOMAIN_ID=100; source /opt/ros/humble/setup.zsh; "
         "source /home/ubuntu/ros2_ws/install/setup.zsh; "
         f"printf %s {payload} | base64 -d > {REMOTE}; HOME_RETURN_INNER=1 python3 {REMOTE}'")
 env=os.environ.copy();env['SSHPASS']=ARM_SSH_PASSWORD
 rc=subprocess.call(['sshpass','-e','ssh','-T','-o','StrictHostKeyChecking=no','-o','ConnectTimeout=10',ROBOT_SSH_TARGET,remote],env=env)
 raise SystemExit(rc)
import rclpy
from servo_controller_msgs.msg import ServoPosition,ServosPosition,ServoStateList
rclpy.init();n=rclpy.create_node('return_home_force_checked');pub=n.create_publisher(ServosPosition,'/servo_controller',1);st={}
def cb(m):
 for s in m.servo_state:st[int(s.id)]=int(s.position)
n.create_subscription(ServoStateList,'/controller_manager/servo_states',cb,10)
try:
 for _ in range(50):rclpy.spin_once(n,timeout_sec=.2)
 print('before',{i:st.get(i) for i in range(1,7)},flush=True)
 while pub.get_subscription_count()<1: rclpy.spin_once(n,timeout_sec=.2)
 msg=ServosPosition();msg.duration=6.;msg.position_unit='pulse'
 for sid,val in ((6,500),(5,600),(4,825),(3,110),(2,500)):
  x=ServoPosition();x.id=sid;x.position=float(val);msg.position.append(x)
 pub.publish(msg);print('home command sent; ID1 unchanged/open',flush=True);time.sleep(7)
 for _ in range(30):rclpy.spin_once(n,timeout_sec=.2)
 print('after',{i:st.get(i) for i in range(1,7)},flush=True)
finally:n.destroy_node();rclpy.shutdown()
