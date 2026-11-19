#!/usr/bin/env python3
"""One-shot authorized validation: home/open -> candidate pregrasp.

Target is candidate id5 from target_ik_20261027: pitch 45 deg, 60 mm pregrasp,
empirical END_TCP_M. ID1 stays open at 300. No descent, no close, no lift.
"""
import base64, os, subprocess, sys, time
from pathlib import Path
D = Path(__file__).resolve().parent
if str(D) not in sys.path:
    sys.path.insert(0, str(D))
REMOTE = '/tmp/move_home_to_candidate_pregrasp.py'
LOG = D / 'move_home_to_candidate_pregrasp.log'
HOME = {6: 500, 5: 600, 4: 825, 3: 110, 2: 500}
TARGET = {6: 491.357, 5: 378.426, 4: 606.875, 3: 165.949, 2: 500.0}

if os.environ.get('CANDIDATE_PREGRASP_INNER') != '1':
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
    payload = base64.b64encode(Path(__file__).read_bytes()).decode()
    remote = ("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "
              "'export ROS_DOMAIN_ID=100; source /opt/ros/humble/setup.zsh; "
              "source /home/ubuntu/ros2_ws/install/setup.zsh; "
              f"printf %s {payload} | base64 -d > {REMOTE}; "
              f"CANDIDATE_PREGRASP_INNER=1 python3 {REMOTE}'")
    env = os.environ.copy(); env['SSHPASS'] = ARM_SSH_PASSWORD
    cmd = ['sshpass', '-e', 'ssh', '-T', '-o', 'StrictHostKeyChecking=no',
           '-o', 'ConnectTimeout=10', ROBOT_SSH_TARGET, remote]
    lines = []
    with subprocess.Popen(cmd, env=env, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, text=True, bufsize=1) as p:
        assert p.stdout is not None
        for line in p.stdout:
            print(line, end='', flush=True); lines.append(line)
        rc = p.wait()
    LOG.write_text(''.join(lines), encoding='utf-8')
    print(f'日志：{LOG}')
    raise SystemExit(rc)

import rclpy
from kinematics_msgs.srv import GetRobotPose
from servo_controller_msgs.msg import ServoPosition, ServosPosition, ServoStateList

rclpy.init()
node = rclpy.create_node('move_home_to_candidate_pregrasp')
pub = node.create_publisher(ServosPosition, '/servo_controller', 1)
fk = node.create_client(GetRobotPose, '/kinematics/get_current_pose')
states = {}

def cb(msg):
    for s in msg.servo_state:
        states[int(s.id)] = int(s.position)

node.create_subscription(ServoStateList, '/controller_manager/servo_states', cb, 10)

def spin(n=30):
    for _ in range(n):
        rclpy.spin_once(node, timeout_sec=.2)

def pose():
    if not fk.wait_for_service(timeout_sec=5):
        raise RuntimeError('FK unavailable')
    fut = fk.call_async(GetRobotPose.Request())
    rclpy.spin_until_future_complete(node, fut, timeout_sec=12)
    if not fut.done() or fut.result() is None:
        raise RuntimeError('FK timeout')
    return fut.result().pose

try:
    spin()
    actual = {i: states.get(i) for i in (6, 5, 4, 3, 2, 1)}
    print('动作前反馈:', actual, flush=True)
    for sid, value in HOME.items():
        if actual.get(sid) is None or abs(actual[sid] - value) > 8:
            raise RuntimeError(f'ID{sid} not home: {actual.get(sid)} vs {value}')
    if actual.get(1) is None or abs(actual[1] - 300) > 8:
        raise RuntimeError(f'ID1 not open 300: {actual.get(1)}')
    before = pose()
    print(f'动作前FK: x={before.position.x:.6f} y={before.position.y:.6f} z={before.position.z:.6f}', flush=True)
    deadline = time.time() + 10
    while pub.get_subscription_count() < 1 and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=.2)
    if pub.get_subscription_count() < 1:
        raise RuntimeError('/servo_controller no subscriber')
    msg = ServosPosition(); msg.duration = 8.0; msg.position_unit = 'pulse'
    for sid in (6, 5, 4, 3, 2):
        item = ServoPosition(); item.id = sid; item.position = float(TARGET[sid])
        msg.position.append(item)
    pub.publish(msg)
    print('候选预抓取已发送:', TARGET, 'ID1保持300', flush=True)
    time.sleep(9.5); spin(10)
    got = {i: states.get(i) for i in (6, 5, 4, 3, 2, 1)}
    print('动作后反馈:', got, flush=True)
    for sid, value in TARGET.items():
        if got.get(sid) is None or abs(got[sid] - value) > 10:
            raise RuntimeError(f'ID{sid} feedback mismatch: {got.get(sid)} vs {value}')
    after = pose()
    print(f'动作后FK: x={after.position.x:.6f} y={after.position.y:.6f} z={after.position.z:.6f}', flush=True)
    print(f'FK变化: dx={(after.position.x-before.position.x)*1000:.3f}mm '
          f'dy={(after.position.y-before.position.y)*1000:.3f}mm '
          f'dz={(after.position.z-before.position.z)*1000:.3f}mm', flush=True)
    print('CANDIDATE_PREGRASP_REACHED; no descent, no close, no lift.', flush=True)
finally:
    node.destroy_node(); rclpy.shutdown()
