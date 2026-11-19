#!/usr/bin/env python3
"""Move from home to D435i provisional high transfer; no descent/close."""
import base64, os, subprocess, sys
from pathlib import Path
D=Path(__file__).resolve().parent
sys.path.insert(0, str(D))
from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
EXPECTED={6:500,5:600,4:825,3:110,2:500,1:300}
TARGET={6:483,5:599,4:852,3:103,2:500,1:300}
INNER=f'''import time, rclpy
from servo_controller_msgs.msg import ServoPosition, ServosPosition, ServoStateList
rclpy.init(); n=rclpy.create_node("execute_d435i_high_from_home")
pub=n.create_publisher(ServosPosition,"/servo_controller",1); states={{}}
def cb(m):
    for s in m.servo_state: states[int(s.id)]=int(s.position)
n.create_subscription(ServoStateList,"/controller_manager/servo_states",cb,10)
try:
    for _ in range(50): rclpy.spin_once(n, timeout_sec=.2)
    actual={{i:states.get(i) for i in range(1,7)}}
    expected={EXPECTED!r}; target={TARGET!r}
    print("before",actual,flush=True)
    for sid,value in expected.items():
        if actual.get(sid) is None or abs(actual[sid]-value)>8:
            raise RuntimeError(f"unexpected state {{actual}} expected {{expected}}")
    while pub.get_subscription_count()<1: rclpy.spin_once(n,timeout_sec=.2)
    msg=ServosPosition(); msg.duration=8.; msg.position_unit="pulse"
    for sid in (6,5,4,3,2):
        item=ServoPosition(); item.id=sid; item.position=float(target[sid]); msg.position.append(item)
    pub.publish(msg); print("sent high transfer",target,flush=True); time.sleep(9)
    for _ in range(40): rclpy.spin_once(n,timeout_sec=.2)
    after={{i:states.get(i) for i in range(1,7)}}; print("after",after,flush=True)
    for sid,value in target.items():
        if after.get(sid) is None or abs(after[sid]-value)>8:
            raise RuntimeError(f"feedback mismatch {{after}} target {{target}}")
    print("high transfer complete; ID1 open; no descent/no close",flush=True)
finally:
    n.destroy_node(); rclpy.shutdown()
'''
payload=base64.b64encode(INNER.encode()).decode()
remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc " + repr(
    "export ROS_DOMAIN_ID=100; source /opt/ros/humble/setup.zsh; "
    "source /home/ubuntu/ros2_ws/install/setup.zsh; "
    f"printf %s {payload}|base64 -d>/tmp/execute_d435i_high_from_home.py; "
    "python3 /tmp/execute_d435i_high_from_home.py"))
env=dict(os.environ, SSHPASS=ARM_SSH_PASSWORD)
r=subprocess.run(["sshpass","-e","ssh","-T","-o","StrictHostKeyChecking=no","-o","ConnectTimeout=10",ROBOT_SSH_TARGET,remote],env=env,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=90)
print(r.stdout,end="")
raise SystemExit(r.returncode)
