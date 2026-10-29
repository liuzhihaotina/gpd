"""Read all six servo positions 10 times in a row; exit 0 only if every read is healthy.

Used by ``13_deploy_sdk_patch.sh`` both to prove the patch works and, on failure,
to justify an automatic rollback.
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
            time.sleep(0.5)
            continue
        result = future.result()
        positions = [] if result is None or result.state is None else [
            list(state.position) for state in result.state]
        complete = len(positions) == 6 and all(p for p in positions)
        print(f'  {attempt}: {elapsed:.2f}s positions={positions} {"OK" if complete else "INCOMPLETE"}')
        ok += 1 if complete else 0
        time.sleep(0.3)

    print(f'healthy {ok}/10')
    return 0 if ok == 10 else 2


if __name__ == '__main__':
    raise SystemExit(main())
