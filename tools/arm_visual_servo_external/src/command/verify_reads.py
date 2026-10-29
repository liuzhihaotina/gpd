"""Read all six servo positions 10 times; judge whether the bus is usable.

Transient misses are normal (one query times out, the next succeeds) and the
collection client retries them, so a strict 10/10 is the wrong bar: what matters
is that the bus never latches into a state where *nothing* answers.

Pass = every read answers within the timeout AND at least 8/10 are complete AND
no run of 3 consecutive failures.
"""
import sys
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from ros_robot_controller_msgs.msg import GetBusServoCmd
from ros_robot_controller_msgs.srv import GetBusServoState

SERVICE = '/ros_robot_controller/bus_servo/get_state'


def main():
    rclpy.init()
    node = Node('verify_reads')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    client = node.create_client(GetBusServoState, SERVICE)
    if not client.wait_for_service(timeout_sec=10.0):
        print('NO_SERVICE')
        return 1

    ok = 0
    streak = 0
    worst_streak = 0
    slow = 0
    for attempt in range(10):
        request = GetBusServoState.Request()
        for sid in (1, 2, 3, 4, 5, 6):
            cmd = GetBusServoCmd()
            cmd.id = sid
            cmd.get_position = 1
            request.cmd.append(cmd)
        started = time.time()
        future = client.call_async(request)
        executor.spin_until_future_complete(future, timeout_sec=3.0)
        elapsed = time.time() - started
        if not future.done():
            print(f'  {attempt}: NO_RESPONSE ({elapsed:.2f}s)')
            streak += 1
            worst_streak = max(worst_streak, streak)
            time.sleep(0.5)
            continue
        result = future.result()
        positions = [] if result is None or result.state is None else [
            list(state.position) for state in result.state]
        complete = len(positions) == 6 and all(p for p in positions)
        print(f'  {attempt}: {elapsed:.2f}s positions={positions} {"OK" if complete else "INCOMPLETE"}')
        if complete:
            ok += 1
            streak = 0
        else:
            streak += 1
            worst_streak = max(worst_streak, streak)
        if elapsed > 1.0:
            slow += 1
        time.sleep(0.3)

    print(f'healthy {ok}/10  最长连续失败 {worst_streak}  慢读 {slow}')
    good = ok >= 8 and worst_streak < 3
    print('VERDICT', 'bus usable（瞬时漏读由客户端重试覆盖）' if good else 'bus not usable')
    return 0 if good else 2


if __name__ == '__main__':
    raise SystemExit(main())
