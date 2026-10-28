#!/usr/bin/env python3
"""Read servo pulse state, then command current+delta (relative move).

Target servo defaults to ID1 (gripper). For ID1 the documented direction is
300 = open, ~550 = closed; so `--delta +10` closes a little, `-10` opens.

Path (default): ssh pi@<host> -> `docker exec` ArmPiUltra -> sourced ROS2 ->
rclpy reads /controller_manager/servo_states, computes target = current+delta,
publishes ONE ServosPosition entry on /servo_controller, then re-reads the
topic.

Semantics caveat (audited 2026-10-21): /controller_manager/servo_states is
published by controller_manager from ServoManager's stored *command target*,
not an independent hardware angle read. The value returned here therefore
tracks the last commanded pulse. Output labels it `state_semantics` so no
report reads it as physical arrival.

Guards:
  * delta must be signed decimal, non-zero
  * target must stay inside [--min-pulse, --max-pulse] (default 0..1000);
    no clamp: out-of-range is refused
  * `--dry-run` reads state and prints the plan only, publishes nothing
  * real move needs `--yes` or an interactive `yes`

Examples:
  python3 servo_delta_move.py --delta -10 --dry-run
  python3 servo_delta_move.py --delta +10 --yes
  python3 servo_delta_move.py --delta -20 --yes
  python3 servo_delta_move.py --delta 10 --yes --local   # inside container

Hardware closed loop (requires bounded read SDK, deployed 2026-10-25):
  python3 servo_delta_move.py --source hw --delta 10 --dry-run
  python3 servo_delta_move.py --source hw --delta 10 --tolerance 3 --yes

All six axes in one invocation (read all, send only non-zero deltas):
  python3 servo_delta_move.py --deltas 0,10,0,0,0,0 --source hw --yes
  python3 servo_delta_move.py --deltas 0,0,0,0,0,0        # read-only report

With --deltas, zero entries are still read and reported but are not included in
the outgoing message: hardware readback units are not command units, so
re-sending a zero-delta axis at its read value could move it.

The loop keeps an integral command value: each iteration sends
`command += clamp(goal - hardware, +/-max_step)`. This absorbs the measured
command<->hardware offset (~11 pulses) and gain (~0.76) without assuming a
mapping. It aborts on read failure, bounds, or N iterations without progress.
"""
import argparse
import base64
import json
import os
import shlex
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

DEFAULT_CONFIG = Path('/ws/docs/真机/tmp/commands/command_config.py')
DEFAULT_DATA = Path('/ws/tools/arm_visual_servo_external/data/tmp')
CONTAINER = 'ArmPiUltra'
REMOTE_USER = 'ubuntu'
REMOTE_CWD = '/home/ubuntu'
DEFAULT_HOST = '192.168.43.185'
DEFAULT_USER = 'pi'
DEFAULT_PASSWORD = 'raspberrypi'
REMOTE_SCRIPT = '/tmp/servo_delta_move_inner.py'
RESULT_PREFIX = 'RESULT '
STATE_SEMANTICS = ('/controller_manager/servo_states is the controller command-target '
                   'cache, not an independent hardware angle measurement')


class Refused(RuntimeError):
    """Plan or runtime guard rejected the move; nothing was published."""


# --------------------------------------------------------------------------
# pure planning helpers (offline testable)
# --------------------------------------------------------------------------
def parse_delta(text):
    """Accept '10', '+10', '-10'. Fail closed on junk / zero."""
    if isinstance(text, int) and not isinstance(text, bool):
        value = text
    elif isinstance(text, str):
        raw = text.strip()
        if not raw:
            raise Refused('delta_empty')
        body = raw[1:] if raw[0] in '+-' else raw
        if not body.isdigit():
            raise Refused(f'delta_not_decimal:{raw}')
        value = int(raw)
    else:
        raise Refused('delta_not_int_or_str')
    if value == 0:
        raise Refused('delta_zero_is_noop')
    return value


def parse_deltas(text):
    """Six comma-separated signed pulse deltas for servo IDs 1..6; zeros allowed."""
    parts = [part.strip() for part in str(text).split(',')]
    if len(parts) != 6:
        raise Refused('deltas_requires_six_comma_separated_values')
    values = []
    for raw in parts:
        body = raw[1:] if raw[:1] in '+-' else raw
        if not body.isdigit():
            raise Refused('delta_not_decimal:' + raw)
        values.append(int(raw))
    return values


def plan_target(current, delta, *, min_pulse=0, max_pulse=1000):
    """current + delta; only the final target is bounded, delta is not capped."""
    if type(current) is not int:
        raise Refused('current_pulse_not_int')
    if type(delta) is not int or delta == 0:
        raise Refused('delta_invalid')
    if not (0 <= min_pulse < max_pulse <= 1000):
        raise Refused('pulse_bounds_invalid')
    if not min_pulse <= current <= max_pulse:
        raise Refused(f'current_{current}_outside_{min_pulse}_{max_pulse}')
    target = current + delta
    if not min_pulse <= target <= max_pulse:
        raise Refused(f'target_{target}_outside_{min_pulse}_{max_pulse}')
    return target


def build_ros_message(servo_id, target_pulse, duration_s):
    """Single-entry ServosPosition payload; other axes stay untouched."""
    return {
        'duration': float(duration_s),
        'position_unit': 'pulse',
        'position': [{'id': int(servo_id), 'position': float(target_pulse)}],
    }


# --------------------------------------------------------------------------
# remote / local ROS program (self-contained; config injected as JSON)
# --------------------------------------------------------------------------
INNER_PROGRAM = r'''
import json, sys, time
CFG = json.loads(r"""__CFG__""")

def emit(**row):
    line = json.dumps(row, ensure_ascii=False)
    sys.stdout.write('RESULT ' + line + '\n')
    sys.stdout.flush()
    try:
        with open('/tmp/servo_delta_move_journal.jsonl', 'a') as fh:
            fh.write(json.dumps({'ts': time.time(), 'row': row}, ensure_ascii=False) + '\n')
    except Exception:
        pass

axes_cfg = [(int(a['id']), int(a['delta'])) for a in CFG['axes']]
ids = [i for i, _ in axes_cfg]
deltas = dict(axes_cfg)
active = [sid for sid in ids if deltas[sid] != 0]
duration = float(CFG['duration_s'])
tol = int(CFG['tolerance'])
min_p = int(CFG['min_pulse'])
max_p = int(CFG['max_pulse'])
hw_mode = CFG['source'] == 'hw'

try:
    import fcntl
    lock_file = open('/tmp/servo_delta_move.lock', 'a+')
    fcntl.flock(lock_file, fcntl.LOCK_EX | fcntl.LOCK_NB)
except BlockingIOError:
    emit(status='REFUSED', reason='another_instance_running')
    raise SystemExit(2)
except Exception:
    lock_file = None

try:
    import rclpy
    from servo_controller_msgs.msg import ServoPosition, ServosPosition, ServoStateList
    from ros_robot_controller_msgs.srv import GetBusServoState
    from ros_robot_controller_msgs.msg import GetBusServoCmd
except Exception as exc:
    emit(status='ERROR', reason='ros_import_failed', detail=type(exc).__name__)
    raise SystemExit(2)

node = None
rclpy.init()
try:
    node = rclpy.create_node('servo_delta_move')
    states = {}
    sample_seq = [0]

    def on_state(msg):
        rows = getattr(msg, 'servo_state', None)
        if rows is None:
            rows = getattr(msg, 'states', []) or []
        for item in rows:
            try:
                states[int(item.id)] = int(item.position)
            except (AttributeError, TypeError, ValueError):
                continue
        sample_seq[0] += 1

    node.create_subscription(ServoStateList, CFG['state_topic'], on_state, 10)

    def spin_until(predicate, timeout_s):
        deadline = time.monotonic() + float(timeout_s)
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if predicate():
                return True
        return False

    def spin_future(future, timeout_s):
        deadline = time.monotonic() + float(timeout_s)
        while time.monotonic() < deadline and not future.done():
            rclpy.spin_once(node, timeout_sec=0.1)
        return future.done()

    heartbeat = {'service_available': False, 'replied': False, 'elapsed_s': None}
    if CFG['heartbeat']:
        try:
            from rcl_interfaces.srv import GetParameters
            hb = node.create_client(GetParameters, CFG['heartbeat_service'])
            if hb.wait_for_service(timeout_sec=CFG['heartbeat_wait_s']):
                heartbeat['service_available'] = True
                req = GetParameters.Request()
                req.names = ['diagnostic_readback']
                started = time.monotonic()
                fut = hb.call_async(req)
                hb_deadline = started + CFG['heartbeat_timeout_s']
                while time.monotonic() < hb_deadline and not fut.done():
                    rclpy.spin_once(node, timeout_sec=0.1)
                heartbeat['elapsed_s'] = round(time.monotonic() - started, 4)
                heartbeat['replied'] = bool(fut.done() and fut.result() is not None)
        except Exception as exc:
            heartbeat['error'] = type(exc).__name__
        emit(stage='heartbeat', **heartbeat)
        if not heartbeat['replied'] and not CFG['dry_run']:
            emit(status='REFUSED', reason='driver_heartbeat_failed_no_safe_move',
                 heartbeat=heartbeat, motion_sent=False)
            raise SystemExit(2)

    hw_client = None
    if hw_mode:
        try:
            hw_client = node.create_client(GetBusServoState, CFG['hw_service'])
            if not hw_client.wait_for_service(timeout_sec=CFG['hw_service_wait_s']):
                emit(status='REFUSED', reason='hw_service_unavailable',
                     service=CFG['hw_service'], motion_sent=False)
                raise SystemExit(2)
        except SystemExit:
            raise
        except Exception as exc:
            emit(status='REFUSED', reason='hw_service_error',
                 detail=type(exc).__name__, motion_sent=False)
            raise SystemExit(2)

    def read_cache_all():
        def ready():
            return all(states.get(i) is not None for i in ids)
        if not spin_until(ready, CFG['state_timeout_s']):
            return None, 'missing:' + ','.join(str(i) for i in ids if states.get(i) is None)
        return {i: states[i] for i in ids}, None

    def read_hw_all():
        req = GetBusServoState.Request()
        for sid in ids:
            cmd = GetBusServoCmd()
            cmd.id = sid
            cmd.get_position = 1
            req.cmd.append(cmd)
        fut = hw_client.call_async(req)
        if not spin_future(fut, CFG['hw_read_timeout_s']):
            return None, 'timeout'
        try:
            res = fut.result()
        except Exception as exc:
            return None, 'exception:' + type(exc).__name__
        if res is None or not res.state:
            return None, 'empty_state'
        values = {}
        for index, sid in enumerate(ids):
            positions = []
            try:
                positions = list(res.state[index].position)
            except (AttributeError, IndexError, TypeError):
                positions = []
            values[sid] = int(positions[0]) if positions else None
        missing = [str(i) for i in ids if values.get(i) is None]
        if missing:
            return values, 'missing:' + ','.join(missing)
        return values, None

    read_all = read_hw_all if hw_mode else read_cache_all
    current, why = read_all()
    emit(stage='measured', source=CFG['source'], current=current, error=why,
         active_axes=active, state_semantics=(None if hw_mode else CFG['state_semantics']))
    if current is None or why is not None:
        # All six servos silent at once is a different fault from one bad reply:
        # the bus itself is not answering (unpowered rail, dead adapter, or
        # servos in protection). Name it so recovery can act on it instead of
        # guessing from a generic read failure.
        all_missing = bool(why) and str(why).startswith('missing:') and str(why).count(',') >= 5
        reason = ('bus_silent_all_axes' if (hw_mode and all_missing)
                  else ('hardware_read_failed' if hw_mode else 'cache_read_failed'))
        emit(status='REFUSED', reason=reason, detail=why, motion_sent=False)
        raise SystemExit(2)
    for sid in ids:
        if not (min_p <= current[sid] <= max_p):
            emit(status='REFUSED', reason='current_outside_bounds',
                 axis=sid, value=current[sid], bounds=[min_p, max_p])
            raise SystemExit(2)

    goals = {sid: current[sid] + deltas[sid] for sid in ids}
    for sid in ids:
        if not (min_p <= goals[sid] <= max_p):
            emit(status='REFUSED', reason='target_outside_bounds', axis=sid,
                 current=current[sid], delta=deltas[sid], target=goals[sid],
                 bounds=[min_p, max_p])
            raise SystemExit(2)
    plan = [{'id': sid, 'current': current[sid], 'delta': deltas[sid],
             'target': goals[sid], 'send': deltas[sid] != 0} for sid in ids]

    if not active:
        emit(status='NO_CHANGE_READ_ONLY', source=CFG['source'], axes=plan,
             motion_sent=False,
             note='all deltas are zero; all servos were read and nothing was sent')
        raise SystemExit(0)

    if CFG['dry_run']:
        emit(status='DRY_RUN', source=CFG['source'], axes=plan,
             duration_s=duration, motion_sent=False)
        raise SystemExit(0)

    def last_sent_targets():
        try:
            with open('/tmp/servo_delta_move_state.json') as fh:
                row = json.load(fh)
            raw = row.get('targets')
            if isinstance(raw, dict):
                return {int(k): int(v) for k, v in raw.items()}
        except Exception:
            return None
        return None

    pub = node.create_publisher(ServosPosition, CFG['pub_topic'], 1)
    if not spin_until(lambda: pub.get_subscription_count() >= 1,
                      CFG['publisher_timeout_s']):
        emit(status='REFUSED', reason='no_servo_controller_subscriber', axes=plan)
        raise SystemExit(2)

    def publish_targets(targets):
        msg = ServosPosition()
        msg.duration = duration
        msg.position_unit = 'pulse'
        for sid in sorted(targets):
            entry = ServoPosition()
            entry.id = sid
            entry.position = float(targets[sid])
            msg.position.append(entry)
        pub.publish(msg)
        try:
            with open('/tmp/servo_delta_move_state.json', 'w') as fh:
                json.dump({'targets': {str(k): v for k, v in targets.items()},
                           'monotonic_s': time.monotonic()}, fh)
        except Exception:
            pass

    active_goals = {sid: goals[sid] for sid in active}

    if not hw_mode:
        previous = last_sent_targets()
        if (previous == active_goals and len(active) == len(ids)
                and not CFG['allow_duplicate']):
            emit(status='REFUSED', reason='duplicate_target_equals_last_sent',
                 axes=plan, last_sent_targets=previous,
                 detail='cache read is likely stale; last command already targeted this value')
            raise SystemExit(2)
        seq_before_publish = sample_seq[0]
        publish_targets(active_goals)
        emit(stage='published', targets=active_goals, duration_s=duration, axes=plan)

        def fresh_targets():
            if sample_seq[0] <= seq_before_publish:
                return False
            return all(states.get(sid) is not None
                       and abs(states[sid] - active_goals[sid]) <= tol for sid in active)

        fresh = spin_until(fresh_targets, duration + CFG['settle_extra_s'])
        spin_until(lambda: False, CFG['feedback_window_s'])
        rows = []
        ok_all = fresh
        for sid in ids:
            after = states.get(sid)
            if sid in active_goals:
                ok = after is not None and abs(after - active_goals[sid]) <= tol
                ok_all = ok_all and ok
            else:
                ok = True
            rows.append({'id': sid, 'target': active_goals.get(sid, goals[sid]),
                         'cache_after': after,
                         'error': (None if after is None else after - active_goals.get(sid, goals[sid])),
                         'sent': sid in active_goals, 'ok': ok})
        emit(status='MOVED' if ok_all else 'MOVED_FEEDBACK_MISMATCH',
             axes=rows, tolerance=tol, motion_sent=True,
             feedback_from_post_publish_sample=bool(fresh),
             after_semantics=CFG['state_semantics'])
        raise SystemExit(0 if ok_all else 2)

    # ---- hardware closed loop on axes with non-zero delta ----
    hw = current
    commands = {sid: hw[sid] for sid in active}
    stalls = {sid: 0 for sid in active}
    iterations = []
    for it in range(int(CFG['max_iters'])):
        errors = {sid: goals[sid] - hw[sid] for sid in active}
        if all(abs(errors[sid]) <= tol for sid in active):
            break
        for sid in active:
            err = errors[sid]
            if abs(err) <= tol:
                continue
            step = max(-int(CFG['max_step']), min(int(CFG['max_step']), err))
            commands[sid] = commands[sid] + step
            if not (min_p <= commands[sid] <= max_p):
                emit(status='LOOP_ABORT', reason='command_outside_bounds',
                     iteration=it, axis=sid, command=commands[sid],
                     goal=goals[sid], bounds=[min_p, max_p], motion_sent=True)
                raise SystemExit(2)
        publish_targets(commands)
        emit(stage='iteration_sent', iteration=it, commands=dict(commands),
             errors=errors)
        spin_until(lambda: False, duration + CFG['settle_extra_s'])
        new_hw, why = read_hw_all()
        if new_hw is None:
            emit(status='LOOP_ABORT', reason='hardware_read_failed_after_motion',
                 iteration=it, detail=why, commands=dict(commands), motion_sent=True)
            raise SystemExit(2)
        row_axes = []
        stalled_axes = []
        for sid in active:
            moved = abs(new_hw[sid] - hw[sid])
            remaining = abs(goals[sid] - new_hw[sid])
            if remaining > tol and moved <= int(CFG['stall_pulses']):
                stalls[sid] += 1
            else:
                stalls[sid] = 0
            if stalls[sid] >= int(CFG['stall_iters']):
                stalled_axes.append(sid)
            row_axes.append({'id': sid, 'hardware_before': hw[sid],
                             'command': commands[sid], 'hardware_after': new_hw[sid],
                             'error_after': goals[sid] - new_hw[sid], 'moved': moved})
        iterations.append({'iteration': it, 'axes': row_axes})
        emit(stage='iteration_result', iteration=it, axes=row_axes)
        hw = new_hw
        if stalled_axes:
            emit(status='STALLED', stalled_axes=stalled_axes,
                 goals={sid: goals[sid] for sid in active}, final_hardware=hw,
                 final_errors={sid: goals[sid] - hw[sid] for sid in active},
                 tolerance=tol, iterations=iterations, motion_sent=True,
                 hint='no hardware progress; check deadband/mechanical stop or contact')
            raise SystemExit(2)

    final_errors = {sid: goals[sid] - hw[sid] for sid in active}
    reached = all(abs(final_errors[sid]) <= tol for sid in active)
    idle = [{'id': sid, 'hardware': hw[sid], 'delta': 0} for sid in ids if sid not in active]
    emit(status='CLOSED_LOOP_REACHED' if reached else 'CLOSED_LOOP_UNREACHED',
         source='hw', goals={sid: goals[sid] for sid in active},
         final_hardware={sid: hw[sid] for sid in ids},
         final_errors=final_errors, untouched_axes=idle, tolerance=tol,
         iterations=iterations, motion_sent=True)
    raise SystemExit(0 if reached else 2)
finally:
    try:
        if node is not None:
            node.destroy_node()
    except Exception:
        pass
    try:
        rclpy.shutdown()
    except Exception:
        pass
'''


def build_inner_source(cfg):
    """Remote program text with the config JSON injected."""
    return INNER_PROGRAM.replace('__CFG__', json.dumps(cfg, ensure_ascii=False))


# --------------------------------------------------------------------------
# connection config
# --------------------------------------------------------------------------
def load_connection(config_path=DEFAULT_CONFIG):
    """Load target/password without printing them; env overrides win."""
    host = os.environ.get('ROBOT_HOST', DEFAULT_HOST)
    user = os.environ.get('ROBOT_USER', DEFAULT_USER)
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
                candidate = getattr(module, 'ARM_SSH_PASSWORD', '')
                if isinstance(candidate, str):
                    password = candidate
    if not password:
        password = DEFAULT_PASSWORD
    if not host or '\n' in host or not user or '\n' in user:
        raise Refused('ssh_target_invalid')
    return f'{user}@{host}', password


def container_shell(inner_source):
    payload = base64.b64encode(inner_source.encode()).decode()
    setup = (
        'export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-100}; '
        'source /opt/ros/humble/setup.zsh; '
        'source /home/ubuntu/ros2_ws/install/setup.zsh; '
        f'printf %s {payload} | base64 -d > {REMOTE_SCRIPT}; '
        f'python3 {REMOTE_SCRIPT}; rc=$?; rm -f {REMOTE_SCRIPT}; exit $rc'
    )
    return (f'docker exec -i -u {REMOTE_USER} -w {REMOTE_CWD} '
            f'{CONTAINER} /bin/zsh -lc ' + shlex.quote(setup))


def run_remote(inner_source, *, connect_timeout_s=10, timeout_s=120,
               target_and_password=None):
    if not shutil.which('sshpass') or not shutil.which('ssh'):
        raise Refused('ssh_or_sshpass_missing')
    target, password = target_and_password or load_connection()
    argv = [shutil.which('sshpass'), '-e', shutil.which('ssh'), '-T',
            '-o', 'StrictHostKeyChecking=accept-new',
            '-o', 'BatchMode=no',
            '-o', f'ConnectTimeout={connect_timeout_s}',
            '-o', 'NumberOfPasswordPrompts=1',
            target, container_shell(inner_source)]
    env = dict(os.environ, SSHPASS=password)
    try:
        result = subprocess.run(argv, env=env, text=True, stdin=subprocess.DEVNULL,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                timeout=timeout_s, check=False)
    except subprocess.TimeoutExpired:
        raise Refused('remote_timeout')
    return result.returncode, result.stdout


def run_local(inner_source, timeout_s=120):
    with tempfile.TemporaryDirectory(prefix='servo_delta_') as tmp:
        path = Path(tmp) / 'inner.py'
        path.write_text(inner_source, encoding='utf-8')
        env = dict(os.environ)
        env.setdefault('ROS_DOMAIN_ID', '100')
        try:
            result = subprocess.run([sys.executable, str(path)], env=env, text=True,
                                    stdin=subprocess.DEVNULL,
                                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                    timeout=timeout_s, check=False)
        except subprocess.TimeoutExpired:
            raise Refused('local_timeout')
    return result.returncode, result.stdout


def parse_output(text):
    rows = []
    noise = []
    for line in text.splitlines():
        if line.startswith(RESULT_PREFIX):
            try:
                rows.append(json.loads(line[len(RESULT_PREFIX):]))
            except ValueError:
                noise.append(line)
        elif line.strip():
            noise.append(line)
    return rows, noise


# --------------------------------------------------------------------------
# CLI
# --------------------------------------------------------------------------
def build_arg_parser():
    parser = argparse.ArgumentParser(
        description='Read one servo pulse, then command current+delta.',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog='ID1 direction: 300 open, ~550 closed. Positive delta closes.')
    parser.add_argument('--delta', default='+10',
                        help="signed pulse delta, e.g. '10', '+10', '-10' (default +10)")
    parser.add_argument('--servo-id', type=int, default=None, choices=range(1, 7),
                        help='single servo id (default 1 = gripper)')
    parser.add_argument('--deltas', default=None,
                        help="six signed deltas for ID1..ID6, e.g. '0,10,0,0,0,0'")
    parser.add_argument('--duration', type=float, default=2.0,
                        help='motion duration seconds (default 2.0)')
    parser.add_argument('--min-pulse', type=int, default=0)
    parser.add_argument('--max-pulse', type=int, default=1000)
    parser.add_argument('--tolerance', type=int, default=8,
                        help='state acceptance band in pulses (default 8)')
    parser.add_argument('--state-timeout', type=float, default=8.0)
    parser.add_argument('--publisher-timeout', type=float, default=10.0)
    parser.add_argument('--settle-extra', type=float, default=2.0)
    parser.add_argument('--feedback-window', type=float, default=3.0)
    parser.add_argument('--command-timeout', type=float, default=120.0)
    parser.add_argument('--dry-run', action='store_true',
                        help='read state, print plan, publish nothing')
    parser.add_argument('--yes', action='store_true', help='skip interactive confirm')
    parser.add_argument('--allow-duplicate', action='store_true',
                        help='allow re-sending the same target as the last command')
    parser.add_argument('--skip-heartbeat', action='store_true',
                        help='skip the driver param-service heartbeat preflight')
    parser.add_argument('--heartbeat-timeout', type=float, default=3.0)
    parser.add_argument('--heartbeat-wait', type=float, default=5.0)
    parser.add_argument('--source', choices=('cache', 'hw'), default='cache',
                        help="'cache' = old behaviour; 'hw' = bounded hardware read + closed loop")
    parser.add_argument('--max-iters', type=int, default=8,
                        help='closed-loop iteration cap (default 8)')
    parser.add_argument('--max-step', type=int, default=100,
                        help='max pulses per closed-loop iteration (default 100)')
    parser.add_argument('--stall-iters', type=int, default=3,
                        help='abort after this many iterations without hardware progress')
    parser.add_argument('--stall-pulses', type=int, default=2,
                        help='hardware movement at or below this counts as no progress')
    parser.add_argument('--hw-read-timeout', type=float, default=1.0,
                        help='hardware read client timeout seconds (bounded read is 0.3s)')
    parser.add_argument('--hw-service-wait', type=float, default=3.0)
    parser.add_argument('--local', action='store_true',
                        help='run ROS code in this process (inside container)')
    parser.add_argument('--config', default=str(DEFAULT_CONFIG),
                        help='connection config path (default command_config.py)')
    parser.add_argument('--journal-dir', default=str(DEFAULT_DATA),
                        help='host dir for servo_delta_runs.jsonl (default data/)')
    return parser


def main(argv=None):
    args = build_arg_parser().parse_args(argv)
    summary = {'ros_topic': '/servo_controller',
               'state_topic': '/controller_manager/servo_states',
               'state_semantics': STATE_SEMANTICS,
               'source': args.source,
               'dry_run': bool(args.dry_run)}
    try:
        if args.deltas is not None:
            if args.servo_id is not None:
                raise Refused('use_either_deltas_or_servo_id_not_both')
            axes = [{'id': i + 1, 'delta': value}
                    for i, value in enumerate(parse_deltas(args.deltas))]
        else:
            axes = [{'id': 1 if args.servo_id is None else args.servo_id,
                     'delta': parse_delta(args.delta)}]
        if not args.min_pulse <= args.max_pulse <= 1000:
            raise Refused('pulse_bounds_invalid')
        if not 1 <= args.max_step <= 1000:
            raise Refused('max_step_out_of_bound')
        if not 1 <= args.max_iters <= 50:
            raise Refused('max_iters_out_of_bound')
        if not 1 <= args.stall_iters <= 10:
            raise Refused('stall_iters_out_of_bound')
        if not 0.1 <= args.duration <= 10:
            raise Refused('duration_out_of_bound')
        if not 0 <= args.tolerance <= 50:
            raise Refused('tolerance_out_of_bound')
        summary['servo_id'] = axes[0]['id'] if len(axes) == 1 else None
        summary['requested_axes'] = axes
    except Refused as exc:
        summary.update(status='REFUSED', reason=str(exc), motion_sent=False)
        print(json.dumps(summary, indent=2, ensure_ascii=False))
        return 2

    cfg = {
        'axes': axes,
        'duration_s': float(args.duration), 'tolerance': args.tolerance,
        'min_pulse': args.min_pulse, 'max_pulse': args.max_pulse,
        'state_topic': '/controller_manager/servo_states',
        'pub_topic': '/servo_controller',
        'state_timeout_s': float(args.state_timeout),
        'publisher_timeout_s': float(args.publisher_timeout),
        'settle_extra_s': float(args.settle_extra),
        'feedback_window_s': float(args.feedback_window),
        'dry_run': bool(args.dry_run),
        'allow_duplicate': bool(args.allow_duplicate),
        'heartbeat': not args.skip_heartbeat,
        'heartbeat_service': '/ros_robot_controller/get_parameters',
        'heartbeat_timeout_s': float(args.heartbeat_timeout),
        'heartbeat_wait_s': float(args.heartbeat_wait),
        'source': args.source,
        'hw_service': '/ros_robot_controller/bus_servo/get_state',
        'hw_read_timeout_s': float(args.hw_read_timeout),
        'hw_service_wait_s': float(args.hw_service_wait),
        'max_iters': args.max_iters,
        'max_step': args.max_step,
        'stall_iters': args.stall_iters,
        'stall_pulses': args.stall_pulses,
        'state_semantics': STATE_SEMANTICS,
    }
    inner_source = build_inner_source(cfg)
    summary.update(delta_pulse=(axes[0]['delta'] if len(axes) == 1 else None))

    any_motion = any(axis['delta'] != 0 for axis in axes)
    if not args.dry_run and any_motion and not args.yes:
        if not sys.stdin.isatty():
            summary.update(status='REFUSED', motion_sent=False,
                           reason='interactive_confirm_required_use_--yes_or_--dry-run')
            print(json.dumps(summary, indent=2, ensure_ascii=False))
            return 2
        print(f"about to move servo {args.servo_id} by {delta:+d} pulses "
              f"({args.duration}s) via /servo_controller", file=sys.stderr)
        if input("type 'yes' to move: ").strip().lower() != 'yes':
            summary.update(status='REFUSED', motion_sent=False, reason='operator_declined')
            print(json.dumps(summary, indent=2, ensure_ascii=False))
            return 2

    try:
        if args.local:
            code, output = run_local(inner_source, timeout_s=args.command_timeout)
        else:
            code, output = run_remote(
                inner_source, timeout_s=args.command_timeout,
                target_and_password=load_connection(args.config))
    except Refused as exc:
        summary.update(status='ERROR', reason=str(exc), motion_sent=False)
        print(json.dumps(summary, indent=2, ensure_ascii=False))
        return 2

    rows, noise = parse_output(output)
    measured = next((r for r in rows if r.get('stage') == 'measured'), None)
    hw_measured = next((r for r in rows if r.get('stage') == 'hw_measured'), None)
    heartbeat = next((r for r in rows if r.get('stage') == 'heartbeat'), None)
    final = rows[-1] if rows else None
    if heartbeat:
        summary['driver_heartbeat'] = {k: v for k, v in heartbeat.items() if k != 'stage'}
    if measured:
        summary['current_pulse'] = measured.get('current_pulse')
        summary['all_pulses'] = measured.get('all_pulses')
    if hw_measured:
        summary['hardware_pulse_before'] = hw_measured.get('hardware_pulse')
    if final:
        summary.update({k: v for k, v in final.items() if k != 'stage'})
    summary['transport'] = 'local' if args.local else 'ssh+docker'
    summary['exit_code'] = code
    if final is None:
        summary.update(status='ERROR', reason='no_result_line', motion_sent=False)
    if noise:
        summary['console_tail'] = noise[-15:]
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    journal = {'wall_time_utc': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()),
               'argv': sys.argv[1:], 'transport': summary.get('transport'),
               'status': summary.get('status'), 'summary': summary,
               'recovery_hint': ('restart only ros_robot_controller if a hardware '
                                 'get_state call ever froze the driver node')}
    try:
        directory = Path(args.journal_dir)
        directory.mkdir(parents=True, exist_ok=True)
        with (directory / 'servo_delta_runs.jsonl').open('a', encoding='utf-8') as fh:
            fh.write(json.dumps(journal, ensure_ascii=False, allow_nan=False) + '\n')
    except OSError:
        pass
    if final is None:
        return 2
    if final.get('status') in ('MOVED', 'DRY_RUN', 'NO_CHANGE_READ_ONLY',
                               'CLOSED_LOOP_REACHED'):
        return 0
    return 2


if __name__ == '__main__':
    raise SystemExit(main())
