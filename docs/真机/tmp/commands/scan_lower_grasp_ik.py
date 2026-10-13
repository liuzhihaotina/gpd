#!/usr/bin/env python3
"""只读扫描当前候选0位置继续下降时的 IK 可达性。

不移动机械臂，不发布 /servo_controller。
当前实际位置约 x=0.262792 y=0.044448 z=0.073285。
扫描 z 每5mm下降，pitch=40/45，直到0.038285。
"""
import base64, os, re, subprocess, sys
from pathlib import Path

REMOTE="/tmp/scan_lower_grasp_ik.py"
LOG=Path(__file__).resolve().parent/"scan_lower_grasp_ik.log"

if os.environ.get("LOWER_SCAN_INNER")!="1":
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
    payload=base64.b64encode(Path(__file__).read_bytes()).decode("ascii")
    remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
      "'export ROS_DOMAIN_ID=100; export need_compile=False; export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
      "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
      f"printf %s {payload} | base64 -d > {REMOTE}; LOWER_SCAN_INNER=1 python3 {REMOTE}'")
    env=os.environ.copy(); env["SSHPASS"]=ARM_SSH_PASSWORD
    cmd=["sshpass","-e","ssh","-o","StrictHostKeyChecking=no","-o","ConnectTimeout=10",ROBOT_SSH_TARGET,remote]
    lines=[]
    with subprocess.Popen(cmd,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1) as p:
        assert p.stdout is not None
        for line in p.stdout: print(line,end='',flush=True); lines.append(line)
        rc=p.wait()
    LOG.write_text(''.join(lines),encoding='utf-8'); print(f"日志：{LOG}"); raise SystemExit(rc)

X,Y,Z0=0.262792,0.044448,0.073285

def main():
    print('READ-ONLY lower-grasp IK scan')
    print('No /servo_controller message will be published.')
    for z in [Z0-i*.005 for i in range(8)]:
        for pitch in (40.0,45.0):
            request=("{position: [%0.8f, %0.8f, %0.8f], pitch: %0.8f, "
                     "pitch_range: [%0.8f, %0.8f], resolution: 0.5, duration: 5.0}"
                     %(X,Y,z,pitch,pitch,pitch))
            r=subprocess.run(["timeout","20","ros2","service","call","/kinematics/set_pose_target",
                              "kinematics_msgs/srv/SetRobotPose",request],capture_output=True,text=True)
            out=r.stdout+'\n'+r.stderr
            m=re.search(r"pulse=\[([^\]]*)\].*?rpy=\[([^\]]*)\]",out,re.S)
            if not m:
                print(f"z={z:.6f} pitch={pitch:.0f} NO_IK_OR_ERROR",flush=True); continue
            pulse=[int(float(v.strip())) for v in m.group(1).split(',') if v.strip()]
            rpy=[float(v.strip()) for v in m.group(2).split(',') if v.strip()]
            status='IK_OK' if len(pulse)==5 and len(rpy)>=2 and abs(rpy[1]-pitch)<=1 else 'IK_REJECT'
            print(f"z={z:.6f} pitch={pitch:.0f} {status} pulse={pulse} rpy={rpy}",flush=True)
    print('Safety: no servo command was sent.')
    return 0
if __name__=='__main__': raise SystemExit(main())
