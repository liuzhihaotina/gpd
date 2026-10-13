#!/usr/bin/env python3
"""开发机入口：扫描修正 candidate 0 的预抓取退距，只读IK。

当前修正最终点： [0.262498, 0.045098, 0.083694]
approach_base： [0.272942, -0.091747, -0.957645]
测试 final - backoff*approach，backoff=0..30mm。
只调用 CLI IK，不移动机械臂。
"""
import base64, os, re, subprocess, sys
from pathlib import Path

REMOTE="/tmp/scan_corrected_pregrasp_backoff.py"
LOG=Path(__file__).resolve().parent/"scan_corrected_pregrasp_backoff.log"

if os.environ.get("BACKOFF_SCAN_INNER")!="1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
    payload=base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
      "'export ROS_DOMAIN_ID=100; export need_compile=False; export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
      "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
      f"printf %s {payload} | base64 -d > {REMOTE}; BACKOFF_SCAN_INNER=1 python3 {REMOTE}'")
    env=os.environ.copy(); env["SSHPASS"]=ARM_SSH_PASSWORD
    cmd=["sshpass","-e","ssh","-o","StrictHostKeyChecking=no","-o","ConnectTimeout=10",ROBOT_SSH_TARGET,remote]
    lines=[]
    with subprocess.Popen(cmd,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1) as p:
        assert p.stdout is not None
        for line in p.stdout: print(line,end="",flush=True); lines.append(line)
        rc=p.wait()
    LOG.write_text("".join(lines),encoding="utf-8"); print(f"日志：{LOG}"); raise SystemExit(rc)

BASE=[0.262498,0.045098,0.083694]
APPROACH=[0.272942,-0.091747,-0.957645]
PITCH=50.0

def main():
    print("READ-ONLY corrected pregrasp backoff scan")
    print("No /servo_controller message will be published.")
    for mm in range(0,31,5):
        d=mm/1000
        pos=[BASE[i]-d*APPROACH[i] for i in range(3)]
        request=("{position: [%0.8f, %0.8f, %0.8f], pitch: %0.8f, "
                 "pitch_range: [%0.8f, %0.8f], resolution: 0.5, duration: 5.0}"
                 % (*pos,PITCH,PITCH,PITCH))
        result=subprocess.run(["timeout","20","ros2","service","call","/kinematics/set_pose_target",
                               "kinematics_msgs/srv/SetRobotPose",request],capture_output=True,text=True)
        out=result.stdout+"\n"+result.stderr
        m=re.search(r"pulse=\[([^\]]*)\].*?rpy=\[([^\]]*)\]",out,re.S)
        if m:
            pulse=[int(float(v.strip())) for v in m.group(1).split(',') if v.strip()]
            rpy=[float(v.strip()) for v in m.group(2).split(',') if v.strip()]
            status="IK_OK" if len(pulse)==5 and len(rpy)>=2 and abs(rpy[1]-PITCH)<=1 else "IK_REJECT"
            print(f"backoff={mm:02d}mm pos={[round(v,6) for v in pos]} {status} pulse={pulse} rpy={rpy}",flush=True)
        else:
            print(f"backoff={mm:02d}mm pos={[round(v,6) for v in pos]} NO_IK_OR_SERVICE_ERROR",flush=True)
    print("Safety: no servo command was sent.")
    return 0
if __name__=="__main__": raise SystemExit(main())
