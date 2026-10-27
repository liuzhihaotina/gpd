#!/usr/bin/env python3
"""Descend and grasp after visual servo convergence.

Usage:
  python3 grasp_after_servo.py --descend 30 --grip 500 --duration 1.5
  # --descend and --grip are required; old fixed defaults were removed so an
  # arbitrary object cannot inherit the 28mm red-block values by accident.

Steps:
  1. Read current hardware state
  2. Descend: ID3 -= descend_mm * px_per_mm (approx 3.5 px/mm)
  3. Close gripper: ID1 = grip_pulse
  4. Lift: ID3 += 50
"""
import argparse
import json
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from capture_around_move import CONTAINER, REMOTE_USER, load_target, ssh_run


ROS_SETUP = ('export ROS_DOMAIN_ID=100; set +u; '
             'source /opt/ros/humble/setup.zsh >/dev/null 2>&1; '
             'source /home/ubuntu/ros2_ws/install/setup.zsh >/dev/null 2>&1; ')


def container_cmd(target, password, script, timeout=10):
    inner = ROS_SETUP + script
    rc, out, err = ssh_run(target, password,
                           f'docker exec -u {REMOTE_USER} -w /home/ubuntu {CONTAINER} '
                           f'/bin/zsh -lc ' + repr(inner), timeout=timeout)
    return rc, out.decode('utf-8', 'replace'), err.decode('utf-8', 'replace')


def read_hw(target, password):
    rc, out, _ = container_cmd(target, password,
                               'ros2 service call /kinematics/get_bus_servo_state '
                               'kinematics_msgs/srv/GetBusServoState "{ids: [1,2,3,4,5,6]}"',
                               timeout=5)
    if rc != 0:
        return None
    for line in out.splitlines():
        if 'positions:' in line:
            vals = [int(x) for x in line.split('[')[1].split(']')[0].split(',')]
            return {i+1: vals[i] for i in range(6)}
    return None


def publish_position(target, password, positions, duration=1.5):
    """positions: {id: pulse}"""
    entries = ', '.join(f'{{id: {sid}, position: {pos}}}' for sid, pos in sorted(positions.items()))
    msg = (f'{{duration: {duration:.1f}, position_unit: pulse, '
           f'position: [{entries}]}}')
    script = f'ros2 topic pub --once /servo_controller servo_controller_msgs/msg/ServosPosition \'{msg}\''
    rc, out, err = container_cmd(target, password, script, timeout=10)
    return rc == 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--descend', type=int, required=True,
                        help='下降距离 (mm); required, no object-specific default')
    parser.add_argument('--grip', type=int, required=True,
                        help='闭合夹爪目标脉冲; required, derive from object width/opening')
    parser.add_argument('--lift', type=int, default=50, help='抬升量 (ID3 脉冲)')
    parser.add_argument('--duration', type=float, default=1.5, help='每个动作的 duration (s)')
    parser.add_argument('--px-per-mm', type=float, default=3.5, help='ID3 脉冲/mm 估算')
    parser.add_argument('--dry-run', action='store_true', help='只打印，不执行')
    args = parser.parse_args(argv)

    target, password = load_target()
    
    print('1. 读取当前硬件状态...')
    hw = read_hw(target, password)
    if hw is None:
        raise SystemExit('read_hw_failed')
    print(f'   当前: ID3={hw[3]}, ID1={hw[1]}')
    
    # 下降
    descend_pulse = int(args.descend * args.px_per_mm)
    target_3 = hw[3] - descend_pulse
    if target_3 < 100 or target_3 > 500:
        raise SystemExit(f'descend_out_of_range: ID3 would be {target_3}')
    
    print(f'2. 下降 {args.descend}mm (ID3: {hw[3]} → {target_3}, -{descend_pulse} 脉冲)...')
    if not args.dry_run:
        if not publish_position(target, password, {3: target_3}, args.duration):
            raise SystemExit('publish_descend_failed')
        time.sleep(args.duration + 0.5)
    
    # 闭合夹爪
    if args.grip < 300 or args.grip > 800:
        raise SystemExit(f'grip_out_of_range: {args.grip}')
    print(f'3. 闭合夹爪 (ID1: {hw[1]} → {args.grip})...')
    if not args.dry_run:
        if not publish_position(target, password, {1: args.grip}, args.duration):
            raise SystemExit('publish_grip_failed')
        time.sleep(args.duration + 0.5)
    
    # 抬升
    lift_3 = target_3 + args.lift
    if lift_3 < 100 or lift_3 > 500:
        raise SystemExit(f'lift_out_of_range: ID3 would be {lift_3}')
    print(f'4. 抬升 {args.lift} 脉冲 (ID3: {target_3} → {lift_3})...')
    if not args.dry_run:
        if not publish_position(target, password, {3: lift_3}, args.duration):
            raise SystemExit('publish_lift_failed')
        time.sleep(args.duration + 0.5)
    
    print('完成。')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
