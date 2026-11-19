#!/usr/bin/env python3
"""Execute only reviewed high/transfer pose; never descend or close gripper."""
from __future__ import annotations

import argparse
import base64
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET

INNER = r'''import json, time, rclpy
from servo_controller_msgs.msg import ServoPosition, ServosPosition, ServoStateList
from kinematics_msgs.srv import GetRobotPose
spec=json.loads(__SPEC__)
expected={6:500,5:600,4:825,3:110,2:500,1:300}
target={6:504,5:457,4:810,3:248,2:530,1:300}
tol=8
if spec.get("servo_command_sent") is not False: raise RuntimeError("plan not read-only")
c=spec["candidates"]
chosen=[x for x in c if x.get("pitch_deg")==55.2]
if len(chosen)!=1: raise RuntimeError("expected exactly one pitch55.2 candidate")
b=chosen[0]
if b.get("cube_edge_selection_binding_matches") is not True: raise RuntimeError("edge/pose binding mismatch")
if not b.get("all_stages_strict_ik_ok"): raise RuntimeError("strict IK incomplete")
if b.get("stages",{}).get("high",{}).get("execute_pulse_id6_to_id2") != [504,457,810,248,530]: raise RuntimeError("high target differs from reviewed target")
rclpy.init(); n=rclpy.create_node("supervised_center_transfer_high_only")
pub=n.create_publisher(ServosPosition,"/servo_controller",1); states={}
def cb(m):
 for s in m.servo_state: states[int(s.id)]=int(s.position)
n.create_subscription(ServoStateList,"/controller_manager/servo_states",cb,10)
fk=n.create_client(GetRobotPose,"/kinematics/get_current_pose")
def collect(seconds):
 end=time.monotonic()+seconds
 while time.monotonic()<end:
  rclpy.spin_once(n,timeout_sec=.2)
 if not all(i in states for i in range(1,7)): raise RuntimeError("incomplete servo feedback")
try:
 collect(2.5); before={i:states[i] for i in range(1,7)}; print("before",before,flush=True)
 bad={i:(before[i],v) for i,v in expected.items() if abs(before[i]-v)>tol}
 if bad: raise RuntimeError("start state mismatch: "+repr(bad))
 deadline=time.monotonic()+10
 while pub.get_subscription_count()<1 and time.monotonic()<deadline: rclpy.spin_once(n,timeout_sec=.2)
 if pub.get_subscription_count()<1: raise RuntimeError("no servo controller subscriber")
 msg=ServosPosition(); msg.duration=8.0; msg.position_unit="pulse"
 for i in (6,5,4,3,2):
  s=ServoPosition(); s.id=i; s.position=float(target[i]); msg.position.append(s)
 pub.publish(msg); print("sent only high transfer; IDs=[6,5,4,3,2]; gripper untouched",flush=True)
 collect(10); after={i:states[i] for i in range(1,7)}; print("after",after,flush=True)
 bad={i:(after[i],v) for i,v in target.items() if abs(after[i]-v)>tol}
 if bad: raise RuntimeError("target feedback mismatch: "+repr(bad))
 if not fk.wait_for_service(timeout_sec=5): raise RuntimeError("FK service unavailable")
 fut=fk.call_async(GetRobotPose.Request()); rclpy.spin_until_future_complete(n,fut,timeout_sec=12)
 if not fut.done() or fut.result() is None: raise RuntimeError("FK query failed")
 p=fut.result().pose
 print("FK",p.position.x,p.position.y,p.position.z,"orientation",p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z,flush=True)
 print("HIGH_ONLY_COMPLETE; stop for physical inspection; no descent/close/lift/release/home",flush=True)
finally:
 n.destroy_node(); rclpy.shutdown()
'''


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--plan",type=Path,required=True)
    ap.add_argument("--execute",action="store_true",required=True)
    args=ap.parse_args()
    report=json.loads(args.plan.read_text())
    if report.get("planner")!="grid_grasp_v1" or report.get("servo_command_sent") is not False:
        raise SystemExit("reject: unsupported or non-read-only plan")
    selected=report.get("best_feasible_but_not_necessarily_safe")
    if not selected or selected.get("cube_edge_selection_binding_matches") is not True:
        raise SystemExit("reject: no bound high-stage plan")
    payload=base64.b64encode(json.dumps(report).encode()).decode()
    inner=INNER.replace("__SPEC__",repr(json.dumps(report)))
    encoded=base64.b64encode(inner.encode()).decode()
    remote_script="/tmp/supervised_center_transfer_high_only.py"
    command=("export ROS_DOMAIN_ID=100; source /opt/ros/humble/setup.zsh; "
             "source /home/ubuntu/ros2_ws/install/setup.zsh; "
             f"printf %s {shlex.quote(encoded)} | base64 -d > {remote_script}; "
             f"python3 {remote_script}")
    remote=("docker exec -i -u ubuntu ArmPiUltra /bin/zsh -lc "+shlex.quote(command))
    env=os.environ.copy(); env["SSHPASS"]=ARM_SSH_PASSWORD
    result=subprocess.run(["sshpass","-e","ssh","-T","-o","StrictHostKeyChecking=no","-o","ConnectTimeout=10",ROBOT_SSH_TARGET,remote],env=env,timeout=90,check=False)
    return result.returncode

if __name__=="__main__": raise SystemExit(main())
