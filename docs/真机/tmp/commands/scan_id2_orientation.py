#!/usr/bin/env python3
"""Read-only scan of ID2 effect on full FK orientation.

No servo publication. Uses vendor forward_kinematics.so locally in container.
"""
import base64, csv, os, subprocess, sys
from pathlib import Path

REMOTE="/tmp/scan_id2_orientation.py"
LOG=Path(__file__).resolve().parent/"scan_id2_orientation.log"
CSV=Path(__file__).resolve().parent/"scan_id2_orientation.csv"

if os.environ.get("ID2_ORIENT_INNER") != "1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
    payload=base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
            "'export ROS_DOMAIN_ID=100; export need_compile=False; export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
            "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
            "export PYTHONPATH=/home/ubuntu/ros2_ws/src/driver/kinematics:$PYTHONPATH; "
            f"printf %s {payload} | base64 -d > {REMOTE}; ID2_ORIENT_INNER=1 python3 {REMOTE}; "
            "rc=$?; printf __CSV_BEGIN__; if [ -f /tmp/scan_id2_orientation.csv ]; then base64 /tmp/scan_id2_orientation.csv; fi; printf __CSV_END__; exit $rc'")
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
        encoded="".join(text[a:b].split())
        if encoded:
            CSV.write_bytes(base64.b64decode(encoded))
            print(f"CSV：{CSV}")
        else:
            print("远端未生成CSV；请查看日志。", file=sys.stderr)
    print(f"日志：{LOG}"); raise SystemExit(rc)

import csv
from kinematics.transform import pulse2angle
from kinematics.forward_kinematics import ForwardKinematics

BASE=[530,360,735,291]
VALUES=[125,350,428,480,500,520,600,650,875]

def quat_matrix(q):
    x,y,z,w=q
    return [
      [1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
      [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
      [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)],
    ]

def main():
    fk=ForwardKinematics(debug=False)
    rows=[]
    print("READ-ONLY full orientation scan; no servo command",flush=True)
    for id2 in VALUES:
            result=fk.get_fk(pulse2angle(BASE+[id2]))
            if not result:
                print(f"ID2={id2} NO_FK",flush=True); continue
            position, q = result
            quat=[q.x,q.y,q.z,q.w]; R=quat_matrix(quat)
            # Columns are end-effector frame axes expressed in base frame.
            print(f"ID2={id2} quat=({q.x:.6f},{q.y:.6f},{q.z:.6f},{q.w:.6f}) "
                  f"xaxis={R[0][0]:.4f},{R[1][0]:.4f},{R[2][0]:.4f} "
                  f"yaxis={R[0][1]:.4f},{R[1][1]:.4f},{R[2][1]:.4f} "
                  f"zaxis={R[0][2]:.4f},{R[1][2]:.4f},{R[2][2]:.4f}",flush=True)
            rows.append({"id2":id2,"qx":q.x,"qy":q.y,"qz":q.z,"qw":q.w,
                         "xaxis":R[0][0],"xaxis_y":R[1][0],"xaxis_z":R[2][0],
                         "yaxis_x":R[0][1],"yaxis_y":R[1][1],"yaxis_z":R[2][1],
                         "zaxis_x":R[0][2],"zaxis_y":R[1][2],"zaxis_z":R[2][2]})
    with open("/tmp/scan_id2_orientation.csv","w",newline="") as s:
        w=csv.DictWriter(s,fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    print("Safety: no /servo_controller message sent.",flush=True)
    return 0

if __name__=="__main__": raise SystemExit(main())
