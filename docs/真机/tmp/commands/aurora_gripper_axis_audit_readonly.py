#!/usr/bin/env python3
"""Aurora gripper-axis audit: hypothetical FK only, no servo publication.

No camera matrices, plane corrections or D435i geometry are loaded. Output
compares complete FK axes and their XY projections; physical landmark mapping
and view-dependent clockwise sense remain operator-verified, not inferred.
"""
import base64
import json
import os
from pathlib import Path
import shlex
import subprocess

HERE = Path(__file__).resolve().parent


def main():
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    if args.output.exists():
        parser.error('refuse overwrite')
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
    config = {'home': [500,600,825,110], 'inspected_high': [417,336,614,172]}
    inner = r'''
import json, math, time, rclpy
from kinematics_msgs.srv import SetJointValue
poses = json.loads(__POSES__)
rclpy.init()
node = rclpy.create_node('aurora_hypothetical_axis_audit')
client = node.create_client(SetJointValue, '/kinematics/set_joint_value_target')
rows = []
try:
    if not client.wait_for_service(timeout_sec=8):
        raise RuntimeError('FK unavailable')
    for name, arm in poses.items():
        for wrist in [480,500,520]:
            request = SetJointValue.Request()
            request.joint_value = [float(x) for x in arm+[wrist]]
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=10)
            if not future.done() or future.result() is None or not future.result().solution:
                raise RuntimeError('FK failed')
            pose = future.result().pose
            q = pose.orientation
            w,x,y,z = q.w,q.x,q.y,q.z
            norm = math.sqrt(w*w+x*x+y*y+z*z)
            w,x,y,z = w/norm,x/norm,y/norm,z/norm
            matrix = [[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                      [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                      [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]
            # FK frame axes are matrix columns, not rows.
            columns = [[matrix[0][i], matrix[1][i], matrix[2][i]] for i in range(3)]
            axes = {}
            for axis,vector in zip(['x','y','z'],columns):
                normxy = math.hypot(vector[0], vector[1])
                angle = math.degrees(math.atan2(vector[1],vector[0])) % 180 if normxy>1e-8 else None
                axes[axis] = {'base_vector':vector, 'xy_projection_norm':normxy,
                    'xy_unoriented_angle_deg':angle,
                    'angle_minus_Y_deg_mod180':((angle-90+90)%180-90) if angle is not None else None,
                    'tilt_from_horizontal_deg':math.degrees(math.asin(max(-1,min(1,vector[2]))))}
            rows.append({'pose_label':name,'input_id6_to_id2':arm+[wrist],
                'position_xyz_m':[pose.position.x,pose.position.y,pose.position.z],
                'quaternion_wxyz':[q.w,q.x,q.y,q.z],'axes':axes,
                'modeled_height_split_mm_if_62mm_span_along_y':62*abs(columns[1][2])})
    print('__AXIS_AUDIT__'+json.dumps(rows,allow_nan=False),flush=True)
finally:
    node.destroy_node()
    rclpy.shutdown()
'''
    code = inner.replace('__POSES__', repr(json.dumps(config)))
    payload = base64.b64encode(code.encode()).decode()
    shell = ('export ROS_DOMAIN_ID=100;source /opt/ros/humble/setup.zsh;'
             'source /home/ubuntu/ros2_ws/install/setup.zsh;python3 -c '+shlex.quote(
                 'import base64;exec(base64.b64decode('+repr(payload)+'))'))
    remote = 'docker exec -i -u ubuntu ArmPiUltra /bin/zsh -lc '+shlex.quote(shell)
    result = subprocess.run(['sshpass','-e','ssh','-T','-o','StrictHostKeyChecking=no',
                             '-o','ConnectTimeout=10',ROBOT_SSH_TARGET,remote],
                            env=dict(os.environ,SSHPASS=ARM_SSH_PASSWORD),
                            capture_output=True,text=True,timeout=110)
    if result.returncode:
        raise RuntimeError(result.stderr[-1500:])
    marker = '__AXIS_AUDIT__'
    matches = [s[len(marker):] for s in result.stdout.splitlines() if s.startswith(marker)]
    if len(matches)!=1:
        raise RuntimeError('missing/ambiguous FK result')
    report = {'schema':'aurora-gripper-axis-readonly-audit-v1','rows':json.loads(matches[0]),
              'operator_high_clockwise_error_deg_approx':25,
              'mathematical_angles':'unoriented base XY, CCW from +X; not viewer angle',
              'physical_axis_identity_validated':False,
              'physical_clearance_of_wrist_sweep_validated':False,
              'hypothetical_fk_only':True,'D435i_geometry_used':False,
              'new_motion_authorized':False,'servo_command_sent':False}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print('REPORT',args.output)
    for row in report['rows']:
        print(row['pose_label'],row['input_id6_to_id2'][-1],
              {a:round(v['xy_unoriented_angle_deg'],3) for a,v in row['axes'].items()},
              'y_span_height_mm',round(row['modeled_height_split_mm_if_62mm_span_along_y'],3))


if __name__=='__main__':
    main()
