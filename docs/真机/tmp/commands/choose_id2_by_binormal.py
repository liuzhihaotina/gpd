#!/usr/bin/env python3
"""Read-only choose ID2 pulse by matching GPD binormal to FK gripper opening axis.

No servo publication. Uses vendor forward_kinematics.so in ArmPi container.
Current tested IK arm pulses are fixed; ID2 is scanned only in FK.
"""
import base64,csv,math,os,subprocess,sys
from pathlib import Path

REMOTE='/tmp/choose_id2_by_binormal.py'
LOG=Path(__file__).resolve().parent/'choose_id2_by_binormal.log'
CSV=Path(__file__).resolve().parent/'choose_id2_by_binormal.csv'
if os.environ.get('BINORMAL_INNER')!='1':
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
    payload=base64.b64encode(Path(__file__).read_bytes()).decode('ascii')
    remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
      "'export ROS_DOMAIN_ID=100; export need_compile=False; export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
      "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
      "export PYTHONPATH=/home/ubuntu/ros2_ws/src/driver/kinematics:$PYTHONPATH; "
      f"printf %s {payload} | base64 -d > {REMOTE}; BINORMAL_INNER=1 python3 {REMOTE}; "
      "rc=$?; if [ -f /tmp/choose_id2_by_binormal.csv ]; then printf __CSV_BEGIN__; base64 /tmp/choose_id2_by_binormal.csv; printf __CSV_END__; fi; exit $rc'")
    env=os.environ.copy(); env['SSHPASS']=ARM_SSH_PASSWORD
    cmd=['sshpass','-e','ssh','-o','StrictHostKeyChecking=no','-o','ConnectTimeout=10',ROBOT_SSH_TARGET,remote]
    lines=[]
    with subprocess.Popen(cmd,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1) as p:
        assert p.stdout is not None
        for line in p.stdout: print(line,end='',flush=True); lines.append(line)
        rc=p.wait()
    text=''.join(lines); LOG.write_text(text,encoding='utf-8')
    a=text.find('__CSV_BEGIN__')+len('__CSV_BEGIN__'); b=text.find('__CSV_END__',a)
    if a>=len('__CSV_BEGIN__') and b>=a:
        CSV.write_bytes(base64.b64decode(''.join(text[a:b].split()))); print(f'CSV：{CSV}')
    print(f'日志：{LOG}'); raise SystemExit(rc)

import numpy as np
from kinematics.transform import pulse2angle
from kinematics.forward_kinematics import ForwardKinematics

# Candidate 0 GPD frame transformed to base using current offline result.
GPD_BINORMAL={
  0: np.array([-0.291330,0.940818,-0.173168]),
}
# Candidate 0 strict IK pulses; last value replaced by FK scan ID2.
ARM_PULSES={
  (0,50): [530,360,735,291],
  (0,54): [530,328,667,238],
}
ID2_VALUES=list(range(400,561,10))

def normalize(v): return v/np.linalg.norm(v)
def angle_abs(a,b): return math.degrees(math.acos(float(np.clip(abs(np.dot(normalize(a),normalize(b))),-1,1))))

def main():
    fk=ForwardKinematics(debug=False); rows=[]
    for (candidate,pitch),base in ARM_PULSES.items():
        desired=normalize(GPD_BINORMAL[candidate])
        print(f'candidate={candidate} pitch={pitch} desired_binormal={desired}',flush=True)
        best=None
        for id2 in ID2_VALUES:
            result=fk.get_fk(pulse2angle(base+[id2]))
            if not result: continue
            q=result[1]; x,y,z,w=q.x,q.y,q.z,q.w
            R=np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                        [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                        [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
            # Reproject desired binormal perpendicular to actual approach x-axis.
            approach=R[:,0]; target=desired-approach*np.dot(desired,approach)
            if np.linalg.norm(target)<1e-8: continue
            target=normalize(target); actual=R[:,1]
            err=angle_abs(actual,target)
            row={'candidate':candidate,'pitch':pitch,'id2':id2,'error_deg':err,
                 'approach_dot':float(np.dot(approach,desired))}
            rows.append(row)
            if best is None or err<best['error_deg']: best=row
        print('best:',best,flush=True)
    with open('/tmp/choose_id2_by_binormal.csv','w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    print('Safety: no /servo_controller message sent.',flush=True)
    return 0
if __name__=='__main__': raise SystemExit(main())
