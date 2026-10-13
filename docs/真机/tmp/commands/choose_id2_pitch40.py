#!/usr/bin/env python3
"""只读：为修正 candidate 0 的 pitch=40 两段脉冲重新匹配 ID2。

不读取当前舵机状态作为运动条件；只调用容器内 vendor FK。
不发布 /servo_controller，不移动机械臂。
"""
import base64, csv, os, subprocess, sys
from pathlib import Path

REMOTE="/tmp/choose_id2_pitch40.py"
LOG=Path(__file__).resolve().parent/"choose_id2_pitch40.log"
CSV=Path(__file__).resolve().parent/"choose_id2_pitch40.csv"

if os.environ.get("PITCH40_INNER")!="1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
    payload=base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
      "'export ROS_DOMAIN_ID=100; export need_compile=False; export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
      "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
      "export PYTHONPATH=/home/ubuntu/ros2_ws/src/driver/kinematics:$PYTHONPATH; "
      f"printf %s {payload} | base64 -d > {REMOTE}; PITCH40_INNER=1 python3 {REMOTE}; "
      "rc=$?; if [ -f /tmp/choose_id2_pitch40.csv ]; then printf __CSV_BEGIN__; base64 /tmp/choose_id2_pitch40.csv; printf __CSV_END__; fi; exit $rc'")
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
        CSV.write_bytes(base64.b64decode("".join(text[a:b].split()))); print(f"CSV：{CSV}")
    print(f"日志：{LOG}"); raise SystemExit(rc)

import math
import numpy as np
from kinematics.transform import pulse2angle
from kinematics.forward_kinematics import ForwardKinematics

# Latest strict IK results, pitch=40, ID2 placeholder 502.
STAGES={
  "pregrasp": [540,393,675,240,502],
  "grasp":    [540,411,775,322,502],
}
ID2_VALUES=list(range(400,561,5))
# candidate 0 GPD binormal in base frame from current camera transform.
DESIRED=np.array([-0.29133017,0.94081855,-0.17316810])

def norm(v): return v/np.linalg.norm(v)
def abs_angle(a,b): return math.degrees(math.acos(float(np.clip(abs(np.dot(norm(a),norm(b))),-1,1))))

def main():
    fk=ForwardKinematics(debug=False); rows=[]
    print("READ-ONLY pitch=40 ID2 orientation scan")
    print("No /servo_controller message will be published.")
    print("当前机械臂可处于前伸位；本脚本不会读取后移动。")
    for stage,base in STAGES.items():
        best=None
        print(f"=== {stage} base pulse={base[:4]} ID2 scan ===")
        for id2 in ID2_VALUES:
            result=fk.get_fk(pulse2angle(base[:4]+[id2]))
            if not result: continue
            q=result[1]; x,y,z,w=q.x,q.y,q.z,q.w
            R=np.array([
              [1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
              [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
              [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)],
            ])
            approach=R[:,0]
            target=DESIRED-approach*np.dot(DESIRED,approach)
            target=norm(target)
            actual=R[:,1]
            error=abs_angle(actual,target)
            row={"stage":stage,"id2":id2,"error_deg":error,
                 "approach_dot":float(np.dot(approach,DESIRED)),
                 "yaxis_x":actual[0],"yaxis_y":actual[1],"yaxis_z":actual[2]}
            rows.append(row)
            if best is None or error<best["error_deg"]: best=row
        print("best:",best)
    with open("/tmp/choose_id2_pitch40.csv","w",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0])); writer.writeheader(); writer.writerows(rows)
    print("Safety: no /servo_controller message sent.")
    return 0

if __name__=="__main__": raise SystemExit(main())
