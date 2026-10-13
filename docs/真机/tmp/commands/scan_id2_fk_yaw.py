#!/usr/bin/env python3
"""Read-only: scan ID2 pulse and FK yaw for candidate 0 pitch solutions.

No /servo_controller publication. Calls only set_joint_value_target (FK).
"""
import base64
import os
import subprocess
import sys
from pathlib import Path

REMOTE="/tmp/scan_id2_fk_yaw.py"
LOG=Path(__file__).resolve().parent/"scan_id2_fk_yaw.log"
CSV=Path(__file__).resolve().parent/"scan_id2_fk_yaw.csv"

if os.environ.get("ID2_FK_INNER") != "1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
    payload=base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
            "'export ROS_DOMAIN_ID=100; export need_compile=False; export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
            "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
            f"printf %s {payload} | base64 -d > {REMOTE}; ID2_FK_INNER=1 python3 {REMOTE}; "
            "rc=$?; printf __CSV_BEGIN__; base64 /tmp/scan_id2_fk_yaw.csv; printf __CSV_END__; exit $rc'")
    env=os.environ.copy(); env["SSHPASS"]=ARM_SSH_PASSWORD
    cmd=["sshpass","-e","ssh","-o","StrictHostKeyChecking=no","-o","ConnectTimeout=10",ROBOT_SSH_TARGET,remote]
    lines=[]
    with subprocess.Popen(cmd,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1) as p:
        assert p.stdout is not None
        for line in p.stdout: print(line,end="",flush=True); lines.append(line)
        rc=p.wait()
    text="".join(lines); LOG.write_text(text,encoding="utf-8")
    a=text.find("__CSV_BEGIN__")+len("__CSV_BEGIN__"); b=text.find("__CSV_END__",a)
    if a>=len("__CSV_BEGIN__") and b>=a:
        CSV.write_bytes(base64.b64decode("".join(text[a:b].split())))
        print(f"CSV：{CSV}")
    print(f"日志：{LOG}"); raise SystemExit(rc)

import csv, math
import rclpy
from kinematics_msgs.srv import SetJointValue

# candidate 0 exact IK pulse from strict scans; order ID6,5,4,3,2.
SOLUTIONS={50:[530,360,735,291,502],54:[530,328,667,238,502]}
ID2_VALUES=[400,420,428,440,460,480,500,502,520,540,560,580,600]

def quat_yaw(q):
    return math.degrees(math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))

def main():
    rclpy.init(); node=rclpy.create_node("scan_id2_fk_yaw_read_only")
    client=node.create_client(SetJointValue,"/kinematics/set_joint_value_target")
    rows=[]
    try:
        if not client.wait_for_service(timeout_sec=5): raise RuntimeError("FK service unavailable")
        print("READ-ONLY FK scan; no servo command",flush=True)
        for pitch,base in SOLUTIONS.items():
            for id2 in ID2_VALUES:
                pulse=base.copy(); pulse[4]=id2
                req=SetJointValue.Request(); req.joint_value=[float(v) for v in pulse]
                f=client.call_async(req); rclpy.spin_until_future_complete(node,f,timeout_sec=10)
                if not f.done() or f.result() is None: status="TIMEOUT"; yaw=""
                else:
                    res=f.result(); status="FK" if res.solution else "NO_FK"
                    yaw=quat_yaw(res.pose.orientation) if res.solution else ""
                rows.append({"pitch":pitch,"id6":pulse[0],"id5":pulse[1],"id4":pulse[2],"id3":pulse[3],"id2":id2,"status":status,"fk_yaw_deg":yaw})
                print(f"pitch={pitch} ID2={id2} => {status} yaw={yaw}",flush=True)
        with open("/tmp/scan_id2_fk_yaw.csv","w",newline="") as s:
            w=csv.DictWriter(s,fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
        print("Safety: no /servo_controller message sent.",flush=True); return 0
    finally: node.destroy_node(); rclpy.shutdown()

if __name__=="__main__": raise SystemExit(main())
