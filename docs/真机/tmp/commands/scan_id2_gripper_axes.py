#!/usr/bin/env python3
"""Read-only FK scan of gripper frame axes versus ID2.

FK input order is ID6,ID5,ID4,ID3,ID2. No servo command.
Frame convention follows existing GPD code: R[:,0]=approach,
R[:,1]=binormal/opening direction, R[:,2]=tool axis.
"""
import base64, csv, math, os, subprocess, sys
from pathlib import Path
HERE=Path(__file__).resolve().parent
LOG=HERE/'scan_id2_gripper_axes.log'; CSV=HERE/'scan_id2_gripper_axes.csv'; REMOTE='/tmp/scan_id2_gripper_axes.py'
if os.environ.get('GRIPPER_AXES_INNER')!='1':
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
    payload=base64.b64encode(Path(__file__).read_bytes()).decode('ascii')
    remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
      "'export ROS_DOMAIN_ID=100; export need_compile=False; export CAMERA_TYPE=aurora; export CHASSIS_TYPE=None; "
      "source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "
      f"printf %s {payload} | base64 -d > {REMOTE}; GRIPPER_AXES_INNER=1 python3 {REMOTE}; "
      "rc=$?; printf __CSV_BEGIN__; base64 /tmp/scan_id2_gripper_axes.csv; printf __CSV_END__; exit $rc'")
    env=os.environ.copy();env['SSHPASS']=ARM_SSH_PASSWORD
    cmd=['sshpass','-e','ssh','-o','StrictHostKeyChecking=no','-o','ConnectTimeout=10',ROBOT_SSH_TARGET,remote]
    lines=[]
    with subprocess.Popen(cmd,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1) as p:
        assert p.stdout is not None
        for line in p.stdout: print(line,end='',flush=True);lines.append(line)
        rc=p.wait()
    text=''.join(lines);LOG.write_text(text,encoding='utf-8')
    a=text.find('__CSV_BEGIN__')+len('__CSV_BEGIN__');b=text.find('__CSV_END__',a)
    if a>=len('__CSV_BEGIN__') and b>=a:
        CSV.write_bytes(base64.b64decode(''.join(text[a:b].split())));print(f'CSV: {CSV}')
    print(f'LOG: {LOG}');raise SystemExit(rc)

import numpy as np
import rclpy
from kinematics_msgs.srv import SetJointValue
BASES={
    50: [530,360,735,291],
    54: [530,328,667,238],
}
IDS=[350,400,420,440,452,480,500,520,540,560,580,600,620,650,680,698,720]
def quat_matrix(q):
    x,y,z,w=q.x,q.y,q.z,q.w
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
rclpy.init();node=rclpy.create_node('scan_id2_gripper_axes_read_only');client=node.create_client(SetJointValue,'/kinematics/set_joint_value_target');rows=[]
try:
    if not client.wait_for_service(timeout_sec=5): raise RuntimeError('FK unavailable')
    for pitch,base in BASES.items():
      for id2 in IDS:
        req=SetJointValue.Request();req.joint_value=[float(v) for v in base+[id2]]
        f=client.call_async(req);rclpy.spin_until_future_complete(node,f,timeout_sec=10)
        if not f.done() or f.result() is None or not f.result().solution:
            print('pitch',pitch,'ID2',id2,'NO_FK',flush=True);continue
        R=quat_matrix(f.result().pose.orientation)
        row={'pitch':pitch,'id2':id2}
        for name,v in zip(('approach','opening','tool'),R.T):
            row.update({f'{name}_{axis}':float(v[i]) for i,axis in enumerate('xyz')})
        rows.append(row)
        print('pitch',pitch,'ID2',id2,'approach',np.round(R[:,0],5).tolist(),'opening',np.round(R[:,1],5).tolist(),'tool',np.round(R[:,2],5).tolist(),flush=True)
    with open('/tmp/scan_id2_gripper_axes.csv','w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    print('Safety: no /servo_controller message sent.',flush=True)
finally:
    node.destroy_node();rclpy.shutdown()
