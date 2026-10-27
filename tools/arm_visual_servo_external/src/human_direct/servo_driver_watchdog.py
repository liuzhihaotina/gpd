#!/usr/bin/env python3
"""Read-only health watchdog for /ros_robot_controller (no servo bus access).

Heartbeat = standard ROS parameter service `/ros_robot_controller/get_parameters`.
It runs on the driver node's single-threaded executor but touches no serial
port, so it answers in ~ms while the node is healthy and times out when a
blocking `bus_servo_read_and_unpack()` (queue.get(block=True)) has wedged the
executor. The watchdog never calls /ros_robot_controller/bus_servo/get_state:
it must not be able to cause the freeze it is watching for.

Verdicts per probe:
  healthy           service replied inside --probe-timeout
  frozen_suspected  service present (node discovered) but no reply in time
  node_absent       parameter service not discoverable within --wait

Outputs JSONL to /ws/tools/arm_visual_servo_external/data/tmp/servo_driver_watchdog.jsonl
and appends incidents to .../servo_driver_incidents.jsonl. Recovery is printed,
never executed.
"""
import argparse
import base64
import json
import os
import shlex
import shutil
import subprocess
import sys
import time
from pathlib import Path

DEFAULT_CONFIG = Path('/ws/docs/真机/tmp/commands/command_config.py')
DEFAULT_DATA = Path('/ws/tools/arm_visual_servo_external/data/tmp')
CONTAINER = 'ArmPiUltra'
REMOTE_USER = 'ubuntu'
REMOTE_CWD = '/home/ubuntu'
NODE = '/ros_robot_controller'
RESULT_PREFIX = 'PROBE '
RECOVERY = (
    'kill -TERM <driver_pid>; sleep 2; kill -9 <driver_pid> if still alive; '
    'then inside the container: export ROS_DOMAIN_ID=100; source /opt/ros/humble/setup.zsh; '
    'source /home/ubuntu/ros2_ws/install/setup.zsh; '
    'nohup ros2 run ros_robot_controller ros_robot_controller '
    '> /tmp/ros_robot_controller_restart.log 2>&1 & '
    'then verify: timeout 5 ros2 param get /ros_robot_controller diagnostic_readback'
)

PROBE = r'''
import json, os, time
import rclpy
from rclpy.node import Node
from rcl_interfaces.srv import GetParameters

NODE = "__NODE__"
WAIT = float(__WAIT__)
TIMEOUT = float(__TIMEOUT__)
out = {'schema': 'servo_driver_probe_v1',
       'requested_node': NODE, 'wait_s': WAIT, 'probe_timeout_s': TIMEOUT,
       't_utc': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()),
       'hardware_query_sent': False, 'motion_sent': False}

def driver_proc():
    for pid in os.listdir('/proc'):
        if not pid.isdigit():
            continue
        try:
            cmd = open('/proc/%s/cmdline' % pid, 'rb').read().decode('utf-8', 'replace')
        except OSError:
            continue
        if 'lib/ros_robot_controller/ros_robot_controller' not in cmd:
            continue
        row = {'pid': int(pid), 'cmd': cmd.replace('\x00', ' ').strip()}
        try:
            fields = open('/proc/%s/stat' % pid).read().split()
            row['state'] = fields[2]
            row['cpu_ticks'] = int(fields[13]) + int(fields[14])
        except (OSError, IndexError, ValueError):
            pass
        try:
            row['wchan'] = open('/proc/%s/wchan' % pid).read().strip()
        except OSError:
            pass
        try:
            row['rrc_fds'] = [os.readlink('/proc/%s/fd/%s' % (pid, fd))
                              for fd in os.listdir('/proc/%s/fd' % pid)]
            row['rrc_fds'] = [x for x in row['rrc_fds'] if 'rrc' in x or 'ttyUSB' in x]
        except OSError:
            pass
        return row
    return None

out['driver_process'] = driver_proc()
try:
    out['rrc_target'] = os.path.realpath('/dev/rrc')
except OSError:
    pass

rclpy.init()
node = Node('servo_driver_watchdog_probe')
try:
    cli = node.create_client(GetParameters, NODE + '/get_parameters')
    started = time.monotonic()
    out['service_available'] = bool(cli.wait_for_service(timeout_sec=WAIT))
    if out['service_available']:
        req = GetParameters.Request(); req.names = ['diagnostic_readback']
        sent = time.monotonic()
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=TIMEOUT)
        out['elapsed_s'] = round(time.monotonic() - sent, 4)
        out['replied'] = bool(fut.done() and fut.result() is not None)
        if out['replied']:
            out['values'] = [v.bool_value for v in fut.result().values]
    out['total_s'] = round(time.monotonic() - started, 4)
except Exception as exc:
    out['probe_error'] = type(exc).__name__
finally:
    try:
        node.destroy_node()
    except Exception:
        pass
    try:
        rclpy.shutdown()
    except Exception:
        pass
print('PROBE ' + json.dumps(out, ensure_ascii=False))
'''


def load_target(config_path=DEFAULT_CONFIG):
    host = os.environ.get('ROBOT_HOST', '192.168.43.185')
    user = os.environ.get('ROBOT_USER', 'pi')
    password = os.environ.get('ARM_SSH_PASSWORD', '')
    path = Path(config_path)
    if path.is_file():
        import importlib.util
        spec = importlib.util.spec_from_file_location('aurora_connection_config', path)
        if spec and spec.loader:
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            target = getattr(module, 'ROBOT_SSH_TARGET', None)
            if isinstance(target, str) and '@' in target and 'ROBOT_HOST' not in os.environ:
                user, host = target.split('@', 1)
            if not password:
                password = getattr(module, 'ARM_SSH_PASSWORD', '') or ''
    return f'{user}@{host}', password or 'raspberrypi'


def probe(node_name=NODE, wait=5.0, probe_timeout=3.0, config_path=DEFAULT_CONFIG,
          connect_timeout=10, ssh_timeout=40):
    if not shutil.which('sshpass') or not shutil.which('ssh'):
        raise RuntimeError('ssh_or_sshpass_missing')
    source = (PROBE.replace('__NODE__', node_name)
                   .replace('__WAIT__', repr(float(wait)))
                   .replace('__TIMEOUT__', repr(float(probe_timeout))))
    payload = base64.b64encode(source.encode()).decode()
    inner = (
        'export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-100}; '
        'source /opt/ros/humble/setup.zsh; '
        'source /home/ubuntu/ros2_ws/install/setup.zsh; '
        f'printf %s {payload} | base64 -d > /tmp/servo_driver_probe.py; '
        'python3 /tmp/servo_driver_probe.py; rc=$?; rm -f /tmp/servo_driver_probe.py; exit $rc'
    )
    remote = (f'docker exec -i -u {REMOTE_USER} -w {REMOTE_CWD} '
              f'{CONTAINER} /bin/zsh -lc ' + shlex.quote(inner))
    target, password = load_target(config_path)
    argv = [shutil.which('sshpass'), '-e', shutil.which('ssh'), '-T',
            '-o', 'StrictHostKeyChecking=accept-new', '-o', 'BatchMode=no',
            '-o', f'ConnectTimeout={connect_timeout}',
            '-o', 'NumberOfPasswordPrompts=1', target, remote]
    env = dict(os.environ, SSHPASS=password)
    result = subprocess.run(argv, env=env, text=True, stdin=subprocess.DEVNULL,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            timeout=ssh_timeout, check=False)
    for line in result.stdout.splitlines():
        if line.startswith(RESULT_PREFIX):
            return json.loads(line[len(RESULT_PREFIX):])
    raise RuntimeError('no_probe_result_exit_%s' % result.returncode)


def verdict(row):
    if not row.get('service_available'):
        return 'node_absent'
    if not row.get('replied'):
        return 'frozen_suspected'
    return 'healthy'


def append_jsonl(path, row):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('a', encoding='utf-8') as fh:
        fh.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + '\n')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--interval', type=float, default=10.0, help='seconds between probes')
    parser.add_argument('--count', type=int, default=0, help='0 = forever')
    parser.add_argument('--once', action='store_true', help='single probe (equals --count 1)')
    parser.add_argument('--wait', type=float, default=5.0, help='service discovery wait')
    parser.add_argument('--probe-timeout', type=float, default=3.0,
                        help='param reply timeout; >0.5s already indicates a wedge')
    parser.add_argument('--node', default=NODE, help='node name to probe')
    parser.add_argument('--data-dir', default=str(DEFAULT_DATA))
    parser.add_argument('--config', default=str(DEFAULT_CONFIG))
    args = parser.parse_args(argv)

    data_dir = Path(args.data_dir)
    log_path = data_dir / 'servo_driver_watchdog.jsonl'
    incident_path = data_dir / 'servo_driver_incidents.jsonl'
    count = 1 if args.once else args.count
    done = 0
    frozen_streak = 0
    last_code = 0
    while count == 0 or done < count:
        done += 1
        try:
            row = probe(args.node, args.wait, args.probe_timeout, args.config)
            state = verdict(row)
            row['verdict'] = state
            row['wall_time_utc'] = time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime())
            append_jsonl(log_path, row)
            if state == 'healthy':
                frozen_streak = 0
                last_code = 0
                print('healthy pid=%s reply=%ss rrc=%s' % (
                    (row.get('driver_process') or {}).get('pid'),
                    row.get('elapsed_s'), row.get('rrc_target')))
            else:
                frozen_streak += 1
                last_code = 2
                incident = {
                    'wall_time_utc': row['wall_time_utc'], 'verdict': state,
                    'probe': row, 'consecutive': frozen_streak,
                    'driver_pid': (row.get('driver_process') or {}).get('pid'),
                    'recovery_not_executed': RECOVERY,
                }
                append_jsonl(incident_path, incident)
                print('ALERT verdict=%s consecutive=%s pid=%s wchan=%s '
                      'driver_state=%s (logged, no automatic recovery)' % (
                          state, frozen_streak,
                          (row.get('driver_process') or {}).get('pid'),
                          (row.get('driver_process') or {}).get('wchan'),
                          (row.get('driver_process') or {}).get('state')))
                print('recovery: ' + RECOVERY, file=sys.stderr)
        except Exception as exc:
            last_code = 3
            row = {'wall_time_utc': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()),
                   'verdict': 'probe_failed', 'error': type(exc).__name__}
            append_jsonl(log_path, row)
            print('probe_failed %s' % type(exc).__name__, file=sys.stderr)
        if count == 0 or done < count:
            time.sleep(max(0.0, args.interval))
    print('log: %s' % log_path)
    return last_code


if __name__ == '__main__':
    raise SystemExit(main())
