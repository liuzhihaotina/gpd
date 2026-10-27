#!/usr/bin/env python3
"""Resident visual-servo node.  Runs INSIDE the ArmPiUltra container.

  python3 resident_servo_node.py serve            # long-running node
  python3 resident_servo_node.py ctl '{"cmd":"status"}'

The node keeps one RGB subscription, one hardware-read client and one
/servo_controller publisher alive, and runs the image-feature loop locally, so
a servo cycle costs one bounded hardware read + one settle, not an SSH session.

Control is via a Unix socket (mode 0600, same container user only):
  status | teach | start {...} | stop | quit
`start` defaults to dry_run=true.  Motion requires {"execute": true,
"confirm": "yes"}.  Only IDs 3,4,5,6 can ever be commanded; never ID1/ID2.

Guards (any -> HOLD, nothing more is sent; servos keep their last target):
  shared flock /tmp/servo_delta_move.lock (excludes servo_delta_move.py),
  driver heartbeat before start, image header age, image captured after the
  last command settled, hardware read timeout/missing axis, per-axis excursion
  from the start pose, 0..1000 bounds, axis-not-following, error divergence,
  overshoot in apparent size, block lost/clipped/ambiguous, max cycles and
  wall-clock deadline.
"""
import json
import os
import queue
import socket
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import resident_servo_core as core  # noqa: E402

SOCKET_PATH = '/tmp/resident_servo/ctl.sock'
WORK = Path('/tmp/resident_servo')
JOURNAL = WORK / 'journal.jsonl'
GOAL_FILE = WORK / 'goal.json'
LOCK_PATH = '/tmp/servo_delta_move.lock'
IMAGE_TOPIC = '/depth_cam/rgb/image_raw'
PUB_TOPIC = '/servo_controller'
HW_SERVICE = '/ros_robot_controller/bus_servo/get_state'
HEARTBEAT_SERVICE = '/ros_robot_controller/get_parameters'
MAX_IMAGE_BYTES = 16 * 1024 * 1024

START_DEFAULTS = {
    'axes': [6, 5, 3],
    'dry_run': True,
    'gain': 0.6,
    'damping': 0.1,
    'max_step': 12.0,
    'max_excursion': 120,
    'max_lead': 30,
    'max_cycles': 60,
    'deadline_s': 90.0,
    'duration_s': 0.2,
    'settle_s': 0.15,
    'max_image_age_s': 0.6,
    'hw_timeout_s': 0.6,
    'hw_arrival_tol': 3,
    # 2.0 s was too short on hardware: an 8-pulse step at duration 0.2 s timed
    # out at cycle 2 (2026-10-27 23:31). 4.0 s covers the observed settle time.
    'hw_arrival_timeout': 4.0,
    'broyden': False,
    # steps below this cannot move the servo; report subpulse_limit instead
    'min_effective_pulse': 3.0,
    'stride': 2,
    'lost_cycles': 2,
    'overshoot_tol_mult': 4.0,
}


# --------------------------------------------------------------------------
# helpers usable without ROS (tested offline)
# --------------------------------------------------------------------------
def decode_rgb(message):
    """rgb8/bgr8 with row padding; rejects truncated data."""
    import numpy as np
    width, height, step = int(message.width), int(message.height), int(message.step)
    if (not 0 < width <= 4096 or not 0 < height <= 4096 or step < width * 3
            or step * height > MAX_IMAGE_BYTES or message.encoding not in ('rgb8', 'bgr8')):
        raise ValueError('unsupported_image')
    raw = memoryview(bytes(message.data)).cast('B')
    if len(raw) != step * height:
        raise ValueError('image_length_mismatch')
    rgb = np.ndarray((height, width, 3), dtype=np.uint8, buffer=raw,
                     strides=(step, 3, 1)).copy()
    return rgb[:, :, ::-1].copy() if message.encoding == 'bgr8' else rgb


def merge_start(params):
    """Validate a start request against defaults; raise ValueError on junk."""
    if not isinstance(params, dict):
        raise ValueError('start_params_must_be_object')
    unknown = set(params) - set(START_DEFAULTS) - {'cmd', 'execute', 'confirm', 'goal', 'tolerance'}
    if unknown:
        raise ValueError('unknown_params:' + ','.join(sorted(unknown)))
    cfg = dict(START_DEFAULTS)
    cfg.update({k: v for k, v in params.items() if k in START_DEFAULTS})
    cfg['axes'] = [int(a) for a in cfg['axes']]
    if any(a in core.FORBIDDEN_AXES for a in cfg['axes']):
        raise ValueError('gripper_and_wrist_roll_forbidden')
    if any(a not in core.ALLOWED_AXES for a in cfg['axes']) or len(set(cfg['axes'])) != len(cfg['axes']):
        raise ValueError('axes_must_be_unique_subset_of_3_4_5_6')
    execute = params.get('execute') is True and params.get('confirm') == 'yes'
    if params.get('execute') and not execute:
        raise ValueError('execute_requires_confirm_yes')
    cfg['dry_run'] = not execute
    limits = {'gain': (0.05, 1.0), 'damping': (0.0, 2.0), 'max_step': (1.0, 20.0),
              'max_excursion': (5, 150), 'max_lead': (5, 60), 'max_cycles': (1, 300),
              'deadline_s': (1.0, 300.0), 'duration_s': (0.05, 3.0), 'settle_s': (0.0, 1.5),
              'max_image_age_s': (0.1, 2.0), 'hw_timeout_s': (0.2, 2.0),
              'min_effective_pulse': (0.0, 10.0),
              'hw_arrival_tol': (1, 10), 'hw_arrival_timeout': (0.5, 10.0),
              'lost_cycles': (1, 10), 'overshoot_tol_mult': (1.5, 20.0)}
    for key, (low, high) in limits.items():
        value = float(cfg[key])
        if not low <= value <= high:
            raise ValueError(f'{key}_outside_{low}_{high}')
    if int(cfg['stride']) not in (1, 2, 4):
        raise ValueError('stride_must_be_1_2_4')
    goal = params.get('goal')
    tolerance = params.get('tolerance')
    for name, table in (('goal', goal), ('tolerance', tolerance)):
        if table is None:
            continue
        if not isinstance(table, dict) or set(table) != set(core.FEATURES):
            raise ValueError(f'{name}_needs_u_v_s')
        if any(not isinstance(table[k], (int, float)) for k in core.FEATURES):
            raise ValueError(f'{name}_values_numeric')
    if tolerance is not None and any(float(tolerance[k]) <= 0 for k in core.FEATURES):
        raise ValueError('tolerance_positive')
    cfg['goal'] = goal
    cfg['tolerance'] = tolerance
    return cfg


def send_ctl(request, path=SOCKET_PATH, timeout_s=10.0):
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
        client.settimeout(timeout_s)
        client.connect(path)
        client.sendall(json.dumps(request).encode() + b'\n')
        data = b''
        while not data.endswith(b'\n'):
            chunk = client.recv(65536)
            if not chunk:
                break
            data += chunk
    return json.loads(data.decode() or '{}')


# --------------------------------------------------------------------------
# ROS node
# --------------------------------------------------------------------------
class ResidentServo:
    def __init__(self):
        import fcntl
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image
        from servo_controller_msgs.msg import ServoPosition, ServosPosition
        from ros_robot_controller_msgs.srv import GetBusServoState
        from ros_robot_controller_msgs.msg import GetBusServoCmd
        from rcl_interfaces.srv import GetParameters

        WORK.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.lock_file = open(LOCK_PATH, 'a+')
        try:
            fcntl.flock(self.lock_file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit('REFUSED another servo writer holds ' + LOCK_PATH)

        self.rclpy = rclpy
        self.msg = {'ServoPosition': ServoPosition, 'ServosPosition': ServosPosition,
                    'GetBusServoState': GetBusServoState, 'GetBusServoCmd': GetBusServoCmd,
                    'GetParameters': GetParameters}
        rclpy.init()
        self.node = rclpy.create_node('resident_visual_servo')
        self.image = None  # (rgb_message, receive_wall)
        self.node.create_subscription(Image, IMAGE_TOPIC, self._on_image, qos_profile_sensor_data)
        self.pub = self.node.create_publisher(ServosPosition, PUB_TOPIC, 1)
        self.hw_client = self.node.create_client(GetBusServoState, HW_SERVICE)
        self.hb_client = self.node.create_client(GetParameters, HEARTBEAT_SERVICE)

        self.requests = queue.Queue()
        self.quit = False
        self.run = None          # dict while a start is active
        self.last_result = None  # final status of previous run
        self.last_obs = None

    # ---------------- io primitives ----------------
    def _on_image(self, message):
        self.image = (message, time.time())

    def journal(self, **row):
        row['wall'] = round(time.time(), 3)
        with open(JOURNAL, 'a') as fh:
            fh.write(json.dumps(row, ensure_ascii=False) + '\n')

    def spin_future(self, future, timeout_s):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline and not future.done():
            self.rclpy.spin_once(self.node, timeout_sec=0.01)
        return future.done()

    def read_hw(self, axes, timeout_s):
        if not self.hw_client.service_is_ready():
            return None, 'hw_service_not_ready'
        req = self.msg['GetBusServoState'].Request()
        for sid in axes:
            cmd = self.msg['GetBusServoCmd']()
            cmd.id = int(sid)
            cmd.get_position = 1
            req.cmd.append(cmd)
        fut = self.hw_client.call_async(req)
        if not self.spin_future(fut, timeout_s):
            return None, 'hw_read_timeout'
        res = fut.result()
        if res is None or not res.state:
            return None, 'hw_read_empty'
        values = {}
        for index, sid in enumerate(axes):
            try:
                values[sid] = int(list(res.state[index].position)[0])
            except (AttributeError, IndexError, TypeError, ValueError):
                return None, f'hw_axis_{sid}_missing'
        return values, None

    def heartbeat(self, timeout_s=1.5):
        if not self.hb_client.wait_for_service(timeout_sec=timeout_s):
            return False
        req = self.msg['GetParameters'].Request()
        req.names = ['diagnostic_readback']
        fut = self.hb_client.call_async(req)
        return self.spin_future(fut, timeout_s) and fut.result() is not None

    def publish(self, targets, duration_s):
        message = self.msg['ServosPosition']()
        message.duration = float(duration_s)
        message.position_unit = 'pulse'
        for sid in sorted(targets):
            if sid not in core.ALLOWED_AXES:  # second line of defence
                raise RuntimeError(f'refusing_axis_{sid}')
            entry = self.msg['ServoPosition']()
            entry.id = int(sid)
            entry.position = float(targets[sid])
            message.position.append(entry)
        self.pub.publish(message)

    def fresh_frame(self, not_before_wall, max_age_s):
        """Latest frame if its *capture stamp* is recent and after not_before_wall."""
        if self.image is None:
            return None, 'no_image'
        message, received = self.image
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        age = time.time() - stamp
        if not -0.05 <= age <= max_age_s:
            return None, f'image_age_{age:.2f}s'
        if stamp < not_before_wall:
            return None, 'waiting_post_motion_frame'
        return (decode_rgb(message), stamp), None

    def save_frame(self, rgb, name):
        try:
            from PIL import Image as PILImage
            PILImage.fromarray(rgb).save(WORK / name)
        except Exception:
            pass

    def wait_hw_arrival(self, axes, targets, tol, timeout_s):
        """Poll hardware until all target axes arrive within tol, or timeout."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            hw, why = self.read_hw(axes, 0.5)
            if hw is None:
                return False, None
            arrived = all(abs(hw[axis] - targets[axis]) <= tol for axis in targets)
            if arrived:
                return True, hw
            time.sleep(0.05)
        hw, _ = self.read_hw(axes, 0.5)
        return False, hw

    # ---------------- requests ----------------
    def handle(self, request):
        cmd = request.get('cmd')
        if cmd == 'status':
            return self.status()
        if cmd == 'stop':
            if self.run:
                self.finish('STOPPED', 'user_stop')
            return {'ok': True, **self.status()}
        if cmd == 'quit':
            if self.run:
                self.finish('STOPPED', 'quit')
            self.quit = True
            return {'ok': True}
        if cmd == 'teach':
            return self.teach(int(request.get('frames', 5)))
        if cmd == 'start':
            return self.start(request)
        return {'ok': False, 'error': 'unknown_cmd'}

    def status(self):
        image_age = None
        if self.image is not None:
            stamp = self.image[0].header.stamp
            image_age = round(time.time() - (stamp.sec + stamp.nanosec * 1e-9), 3)
        run = None
        if self.run:
            run = {k: self.run[k] for k in ('id', 'cycle', 'dry_run', 'axes', 'last_action')}
        return {'ok': True, 'running': bool(self.run), 'run': run, 'last_result': self.last_result,
                'last_observation': self.last_obs, 'image_age_s': image_age,
                'hw_service_ready': self.hw_client.service_is_ready()}

    def teach(self, frames):
        samples, last_stamp = [], 0.0
        deadline = time.monotonic() + 5.0
        while len(samples) < max(1, min(frames, 15)) and time.monotonic() < deadline:
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
            frame, why = self.fresh_frame(last_stamp + 1e-6, 0.6)
            if frame is None:
                continue
            rgb, last_stamp = frame
            feat = core.detect_block(rgb, stride=1)
            if feat['status'] != 'OK':
                return {'ok': False, 'error': 'teach_block_not_ok', 'detection': feat}
            samples.append(feat)
        if not samples:
            return {'ok': False, 'error': 'teach_no_fresh_frame'}
        goal = {}
        for name in core.FEATURES:
            values = sorted(s[name] for s in samples)
            goal[name] = round(values[len(values) // 2], 2)
        hw, why = self.read_hw([1, 2, 3, 4, 5, 6], 1.0)
        record = {'goal': goal, 'frames': len(samples), 'hw': hw, 'hw_error': why,
                  'taught_wall': time.time()}
        GOAL_FILE.write_text(json.dumps(record, indent=2))
        self.save_frame(rgb, 'teach.png')
        self.journal(event='teach', **record)
        return {'ok': True, **record}

    def start(self, request):
        if self.run:
            return {'ok': False, 'error': 'already_running'}
        try:
            cfg = merge_start(request)
        except (ValueError, TypeError) as exc:
            return {'ok': False, 'error': str(exc)}
        goal = cfg['goal']
        if goal is None and GOAL_FILE.is_file():
            goal = json.loads(GOAL_FILE.read_text())['goal']
        if goal is None:
            goal = dict(core.DEFAULT_GOAL)
        if not self.heartbeat():
            return {'ok': False, 'error': 'driver_heartbeat_failed'}
        if not cfg['dry_run'] and self.pub.get_subscription_count() < 1:
            return {'ok': False, 'error': 'no_servo_controller_subscriber'}
        hw, why = self.read_hw(cfg['axes'], cfg['hw_timeout_s'])
        if hw is None:
            return {'ok': False, 'error': why}
        try:
            controller = core.Controller(
                cfg['axes'], hw, goal=goal, tolerance=cfg['tolerance'], gain=cfg['gain'],
                damping=cfg['damping'], max_step=cfg['max_step'],
                max_excursion=int(cfg['max_excursion']), max_lead=cfg['max_lead'],
                max_cycles=int(cfg['max_cycles']), broyden=bool(cfg['broyden']),
                dry_run=cfg['dry_run'],
                min_effective_pulse=float(cfg.get('min_effective_pulse', 3.0)))
        except ValueError as exc:
            return {'ok': False, 'error': str(exc)}
        run_id = time.strftime('%Y%m%d_%H%M%S')
        self.run = {'id': run_id, 'cfg': cfg, 'ctl': controller, 'cycle': 0,
                    'dry_run': cfg['dry_run'], 'axes': cfg['axes'], 'start_hw': hw,
                    'deadline': time.monotonic() + cfg['deadline_s'],
                    'not_before': time.time(), 'lost': 0, 'last_action': None,
                    'first_saved': False}
        self.journal(event='start', run=run_id, cfg=cfg, goal=controller.goal,
                     tolerance=controller.tol, start_hw=hw)
        return {'ok': True, 'run': run_id, 'dry_run': cfg['dry_run'], 'goal': controller.goal,
                'start_hw': hw}

    def finish(self, status, reason, **extra):
        run = self.run
        self.run = None
        self.last_result = {'run': run['id'], 'status': status, 'reason': reason,
                            'cycles': run['cycle'], 'dry_run': run['dry_run'], **extra}
        self.journal(event='finish', **self.last_result)

    # ---------------- control tick ----------------
    def tick(self):
        run = self.run
        if not run:
            return
        cfg = run['cfg']
        if time.monotonic() > run['deadline']:
            return self.finish('HOLD', 'deadline')
        frame, why = self.fresh_frame(run['not_before'], cfg['max_image_age_s'])
        if frame is None:
            if why.startswith('image_age') or why == 'no_image':
                if time.time() - run['not_before'] > 2.0:
                    return self.finish('HOLD', why)
            return
        rgb, stamp = frame
        hw, why = self.read_hw(run['axes'], cfg['hw_timeout_s'])
        if hw is None:
            return self.finish('HOLD', why)
        feat = core.detect_block(rgb, stride=int(cfg['stride']))
        run['cycle'] += 1
        obs = {'cycle': run['cycle'], 'stamp': round(stamp, 3), 'hw': hw,
               'detection': {k: feat.get(k) for k in ('status', 'reasons', 'u', 'v', 's', 'pixels')}}
        self.last_obs = obs
        if not run['first_saved']:
            self.save_frame(rgb, f'{run["id"]}_first.png')
            run['first_saved'] = True
        run['last_rgb'] = rgb
        if feat['status'] != 'OK':
            run['lost'] += 1
            self.journal(event='cycle', run=run['id'], action='lost', **obs)
            run['not_before'] = time.time()
            if run['lost'] >= cfg['lost_cycles']:
                self.save_frame(rgb, f'{run["id"]}_last.png')
                return self.finish('HOLD', 'block_' + ','.join(feat.get('reasons') or ['lost']))
            return
        run['lost'] = 0
        ctl = run['ctl']
        s_limit = ctl.goal['s'] + cfg['overshoot_tol_mult'] * ctl.tol['s']
        if feat['s'] > s_limit:
            self.save_frame(rgb, f'{run["id"]}_last.png')
            return self.finish('HOLD', 'overshoot_too_close', s=feat['s'], s_limit=s_limit)
        decision = ctl.observe(feat, hw)
        run['last_action'] = decision.get('action')
        self.journal(event='cycle', run=run['id'], decision=decision, **obs)
        action = decision['action']
        if action in ('hold', 'converged'):
            self.save_frame(rgb, f'{run["id"]}_last.png')
            status = 'CONVERGED' if action == 'converged' else 'HOLD'
            return self.finish(status, decision.get('reason', 'within_tolerance'),
                               final_hw=hw, decision=decision)
        if action == 'move':
            self.publish(decision['targets'], cfg['duration_s'])
            time.sleep(cfg['duration_s'] + cfg['settle_s'])
            # Wait for hardware to actually arrive at the targets
            arrived, wait_hw = self.wait_hw_arrival(
                run['axes'], decision['targets'], cfg['hw_arrival_tol'], cfg['hw_arrival_timeout'])
            if not arrived:
                self.save_frame(rgb, f'{run["id"]}_last.png')
                return self.finish('HOLD', 'hw_arrival_timeout', last_hw=wait_hw)
            run['not_before'] = time.time()
        else:  # wait / dry_run: just need a newer frame
            run['not_before'] = stamp + 1e-6
            if action == 'dry_run':
                time.sleep(0.2)  # dry-run pacing, no motion

    # ---------------- main loop ----------------
    def serve(self):
        server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        if os.path.exists(SOCKET_PATH):
            os.unlink(SOCKET_PATH)
        old_umask = os.umask(0o177)
        server.bind(SOCKET_PATH)
        os.umask(old_umask)
        server.listen(4)
        threading.Thread(target=self._accept, args=(server,), daemon=True).start()
        self.journal(event='serve', pid=os.getpid())
        try:
            while not self.quit:
                self.rclpy.spin_once(self.node, timeout_sec=0.01)
                while True:
                    try:
                        request, reply = self.requests.get_nowait()
                    except queue.Empty:
                        break
                    try:
                        reply.put(self.handle(request))
                    except Exception as exc:  # report, never crash the loop
                        reply.put({'ok': False, 'error': type(exc).__name__ + ':' + str(exc)[:200]})
                try:
                    self.tick()
                except Exception as exc:
                    if self.run:
                        self.finish('HOLD', 'exception:' + type(exc).__name__ + ':' + str(exc)[:200])
        finally:
            if self.run:
                self.finish('HOLD', 'node_exit')
            server.close()
            try:
                os.unlink(SOCKET_PATH)
            except OSError:
                pass
            self.node.destroy_node()
            self.rclpy.shutdown()

    def _accept(self, server):
        while True:
            try:
                conn, _ = server.accept()
            except OSError:
                return
            threading.Thread(target=self._serve_conn, args=(conn,), daemon=True).start()

    def _serve_conn(self, conn):
        with conn:
            try:
                conn.settimeout(10)
                creds = conn.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12)
                peer_uid = int.from_bytes(creds[4:8], sys.byteorder)
                if peer_uid != os.getuid():
                    conn.sendall(b'{"ok":false,"error":"peer_uid_rejected"}\n')
                    return
                data = b''
                while not data.endswith(b'\n') and len(data) < 65536:
                    chunk = conn.recv(4096)
                    if not chunk:
                        break
                    data += chunk
                request = json.loads(data.decode())
                if not isinstance(request, dict):
                    raise ValueError('request_not_object')
                reply = queue.Queue()
                self.requests.put((request, reply))
                answer = reply.get(timeout=9)
            except Exception as exc:
                answer = {'ok': False, 'error': type(exc).__name__}
            conn.sendall(json.dumps(answer, default=str).encode() + b'\n')


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if argv[:1] == ['serve']:
        if os.environ.get('ROS_DOMAIN_ID') != '100':
            raise SystemExit('REFUSED ROS_DOMAIN_ID=100 required')
        ResidentServo().serve()
        return 0
    if argv[:1] == ['ctl'] and len(argv) == 2:
        print(json.dumps(send_ctl(json.loads(argv[1])), ensure_ascii=False))
        return 0
    print(__doc__)
    return 2


if __name__ == '__main__':
    raise SystemExit(main())
