#!/usr/bin/env python3
"""D435i pre-wrist camera chain, reference-ID2 FK only; diagnostic/read-only.

Reference frame is a VIRTUAL SDK endpoint at ID2=500, not physical link4.
An extrinsic calibrated in that reference frame must not be multiplied by
actual post-wrist FK. No inverse-roll shortcut, URDF/service-frame mixing,
plane correction, IK, servo publisher, or motion authorization exists here.
"""
from __future__ import annotations

import argparse
import base64
import hashlib
import json
import os
from pathlib import Path
import shlex
import subprocess
import time

import numpy as np
import yaml

REFERENCE_ID2 = 500
SERIAL = '261322070298'
FRAME = 'camera_color_optical_frame'
DEFAULT_CALIBRATION = Path('/ws/docs/真机/tmp/data/d435i_handeye_local_20261017_142445/solve_combined_12/d435i_camera_info_candidate_v2.yaml')


def pulses(values):
    if (not isinstance(values, list) or len(values) != 5
            or any(type(x) is not int or not 0 <= x <= 1000 for x in values)):
        raise ValueError('expected five integer pulses ordered ID6,ID5,ID4,ID3,ID2')
    return values


def rigid(matrix):
    matrix = np.asarray(matrix, float)
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        raise ValueError('nonfinite or invalid transform')
    if (not np.allclose(matrix[3], [0, 0, 0, 1], atol=1e-8)
            or not np.allclose(matrix[:3, :3].T @ matrix[:3, :3], np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(matrix[:3, :3]), 1, atol=1e-6)):
        raise ValueError('transform must be proper rigid SE(3)')
    return matrix


def pose_matrix(pose):
    pose = np.asarray(pose, float)
    if pose.shape != (7,) or not np.isfinite(pose).all():
        raise ValueError('expected finite xyz + quaternion wxyz')
    norm = np.linalg.norm(pose[3:])
    if not 0.99 <= norm <= 1.01:
        raise ValueError('invalid quaternion norm')
    w, x, y, z = pose[3:] / norm
    result = np.eye(4)
    result[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
    result[:3, 3] = pose[:3]
    return rigid(result)


def reference_pulses(actual):
    return pulses(actual)[:4] + [REFERENCE_ID2]


def camera_transform(actual_pulses, reference_fk, reference_camera_matrix):
    """Pure chain. Never accept actual wrist FK in place of reference FK."""
    expected = reference_pulses(actual_pulses)
    if pulses(reference_fk['input_pulses_id6_to_id2']) != expected:
        raise ValueError('reference FK input mismatch: upstream joints or ID2 differ')
    if reference_fk.get('solution') is not True:
        raise ValueError('reference FK has no solution')
    return rigid(pose_matrix(reference_fk['pose_xyz_wxyz']) @ rigid(reference_camera_matrix))


def load_calibration(path):
    content = path.read_bytes()
    config = yaml.safe_load(content)
    if (config.get('camera_name') != 'd435i' or str(config.get('serial')) != SERIAL
            or config.get('rgb_frame') != FRAME
            or config.get('schema') != 'd435i-camera-info-candidate-v2'):
        raise ValueError('not expected isolated D435i reference calibration')
    return rigid(config['hand2cam_tf_matrix']), hashlib.sha256(content).hexdigest()


def transform_observation(observation, bundle, hand_camera):
    if observation.get('geometry_frame') != FRAME:
        raise ValueError('observation geometry must be in camera color optical frame')
    if (bundle.get('schema') != 'd435i-reference-fk-bundle-v1'
            or bundle.get('servo_command_sent') is not False
            or bundle.get('execution_allowed') is not False):
        raise ValueError('expected explicitly read-only reference FK bundle')
    actual = pulses(observation['captured_pulses_id6_to_id2'])
    if (pulses(bundle['actual_fk']['input_pulses_id6_to_id2']) != actual
            or bundle['actual_fk'].get('solution') is not True):
        raise ValueError('FK bundle does not match observation capture pulses')
    pose_matrix(bundle['actual_fk']['pose_xyz_wxyz'])
    # This is retrospective geometry, not evidence of synchronized FK sampling.
    transform = camera_transform(actual, bundle['reference_fk'], hand_camera)
    center = np.asarray(observation['center_camera_m'], float)
    if center.shape != (3,) or not np.isfinite(center).all() or center[2] <= 0:
        raise ValueError('invalid camera center')
    axes = []
    for edge in observation.get('edge_vectors_camera', []):
        axis = np.asarray(edge, float)
        if axis.shape != (3,) or not np.isfinite(axis).all() or np.linalg.norm(axis) < 1e-9:
            raise ValueError('invalid 3D edge vector; image PCA angle is not 3D geometry')
        axis = transform[:3, :3] @ (axis / np.linalg.norm(axis))
        axes.append(axis.tolist())
    return {'schema': 'd435i-reference-camera-geometry-diagnostic-v1',
            'center_base_m_candidate': (transform @ np.r_[center, 1])[:3].tolist(),
            'edge_vectors_base_candidate': axes,
            'T_base_camera_candidate': transform.tolist(),
            'captured_pulses_id6_to_id2': actual,
            'camera_reference_pulses_id6_to_id2': reference_pulses(actual),
            'actual_tool_fk': bundle['actual_fk'],
            'actual_tool_fk_used_for_camera': False,
            'calibration_reference_id2_pulse': REFERENCE_ID2,
            'candidate_frame': 'virtual SDK endpoint with ID2=500, not URDF link4',
            'unverified': True, 'deployment_allowed': False,
            'execution_allowed': False, 'servo_command_sent': False,
            'limitations': ['candidate extrinsic remains physically unvalidated',
                            'historical FK computation is not capture-time state proof',
                            'camera-frame invariance does not validate physical TCP or absolute XY',
                            'changing ID2 must not rotate camera, but may move occluding gripper']}


REMOTE = r'''
import json, rclpy
from kinematics_msgs.srv import SetJointValue
actual = json.loads(__PULSES__)
reference = actual[:4] + [500]
rclpy.init()
node = rclpy.create_node('d435i_reference_camera_fk_readonly')
client = node.create_client(SetJointValue, '/kinematics/set_joint_value_target')
result = {}
try:
    if not client.wait_for_service(timeout_sec=8):
        raise RuntimeError('FK service unavailable')
    for name, values in [('actual_fk', actual), ('reference_fk', reference)]:
        request = SetJointValue.Request()
        request.joint_value = [float(x) for x in values]
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=12)
        if not future.done() or future.result() is None or not future.result().solution:
            raise RuntimeError('FK computation failed')
        pose = future.result().pose
        result[name] = {'input_pulses_id6_to_id2': values, 'solution': True,
            'pose_xyz_wxyz': [pose.position.x, pose.position.y, pose.position.z,
                pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z]}
    print('__D435I_REFERENCE_FK__' + json.dumps(result, allow_nan=False), flush=True)
finally:
    node.destroy_node()
    rclpy.shutdown()
'''


def query_fk(actual):
    pulses(actual)
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
    code = REMOTE.replace('__PULSES__', repr(json.dumps(actual)))
    encoded = base64.b64encode(code.encode()).decode()
    shell = ('export ROS_DOMAIN_ID=100; source /opt/ros/humble/setup.zsh; '
             'source /home/ubuntu/ros2_ws/install/setup.zsh; python3 -c ' + shlex.quote(
                 'import base64;exec(base64.b64decode(' + repr(encoded) + '))'))
    remote = 'docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc ' + shlex.quote(shell)
    response = subprocess.run(['sshpass', '-e', 'ssh', '-T', '-o', 'StrictHostKeyChecking=no',
                               '-o', 'ConnectTimeout=10', ROBOT_SSH_TARGET, remote],
                              env=dict(os.environ, SSHPASS=ARM_SSH_PASSWORD),
                              capture_output=True, text=True, timeout=60, check=False)
    if response.returncode:
        raise RuntimeError('FK query failed: ' + response.stderr[-1500:])
    marker = '__D435I_REFERENCE_FK__'
    rows = [line[len(marker):] for line in response.stdout.splitlines() if line.startswith(marker)]
    if len(rows) != 1:
        raise ValueError('missing/ambiguous FK reply')
    result = json.loads(rows[0])
    if result['reference_fk']['input_pulses_id6_to_id2'] != reference_pulses(actual):
        raise ValueError('reference FK reply inputs differ')
    for value in result.values():
        pose_matrix(value['pose_xyz_wxyz'])
    result.update(schema='d435i-reference-fk-bundle-v1',
                  computation_time_unix=time.time(), captured_state_verified=False,
                  purpose='hypothetical FK computation; not a servo position command',
                  execution_allowed=False, servo_command_sent=False)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--query-pulses', nargs=5, type=int,
                        help='read-only hypothetical FK: ID6 ID5 ID4 ID3 actual_ID2')
    parser.add_argument('--observation', type=Path,
                        help='explicit center_camera_m, geometry_frame, captured pulses; not audit JSON')
    parser.add_argument('--fk-bundle', type=Path)
    parser.add_argument('--camera-info', type=Path, default=DEFAULT_CALIBRATION)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error('refuse overwrite existing result')
    if args.query_pulses is not None:
        if args.observation or args.fk_bundle:
            parser.error('choose FK query or offline geometry conversion')
        result = query_fk(args.query_pulses)
    else:
        if not args.observation or not args.fk_bundle:
            parser.error('conversion requires --observation and --fk-bundle')
        hand_camera, digest = load_calibration(args.camera_info)
        result = transform_observation(json.loads(args.observation.read_text()),
                                       json.loads(args.fk_bundle.read_text()), hand_camera)
        result.update(source_observation=str(args.observation),
                      source_fk_bundle=str(args.fk_bundle),
                      calibration_path=str(args.camera_info), calibration_sha256=digest)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    print('read-only result:', args.output)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
