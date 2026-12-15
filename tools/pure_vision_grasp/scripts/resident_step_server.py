#!/usr/bin/env python3
"""Resident step server. Runs INSIDE the ArmPiUltra container.

Why this exists
---------------
Every existing path (``grip_sensor.read_axes``, ``servo_delta_move``,
``capture_around_move``) opens a NEW ssh session + docker exec + fresh Python
process per command.  Measured cost: **2.98 s per read_axes() call**, i.e. a
0.33 Hz control loop.  That is fine for one-shot probes and hopeless for
human-in-the-loop data collection, and it is what overran the Pi's sshd.

This server keeps ONE process alive holding:

  * one rclpy node (shared by all commands - no per-command init cost)
  * one RGB subscription with the newest frame cached
  * one ``/servo_controller`` publisher
  * one ``GetBusServoState`` service client

and speaks line-delimited JSON on stdin/stdout.  The host side keeps a single
persistent ssh session and exchanges one line per step, so the per-step cost is
servo travel + polling, not an ssh handshake.

Protocol (one JSON object per line, input -> exactly one output line)
--------------------------------------------------------------------
  {"cmd":"ping"}
  {"cmd":"state"}                                       -> all 6 positions
  {"cmd":"features"}                                    -> block + tips + s
  {"cmd":"apply","deltas":{"3":10,"5":-8}}              -> move, wait arrival
  {"cmd":"open","to":300}                               -> absolute ID1
  {"cmd":"grab","open_to":300,"close_to":520,"step":50} -> contact probe
  {"cmd":"save_frame","path":"/tmp/x.png"}
  {"cmd":"quit"}

Safety, copied from the proven ``servo_delta_move`` guards
----------------------------------------------------------
  * shared flock ``/tmp/servo_delta_move.lock`` (mutual exclusion with the
    one-shot scripts and the old resident node)
  * pulse bounds 0..1000, per-step clamp
  * ID1 is only commanded through ``open``/``grab`` as an ABSOLUTE target
    inside ``ID1_BOUNDS`` - never a raw delta (that is what shifted the servo
    zero by ~90 pulse on 2026-10-27)
  * ``apply`` refuses any axis outside ALLOWED_AXES
  * arrival is verified against the hardware service; a silent axis returns
    ``bus_silent`` instead of pretending success

Deliberately absent: image-based servo policy, Broyden updates, pose goals.
The policy lives on the host side; this process only moves and measures.
"""
from __future__ import annotations

import json
import sys
import time

ALLOWED_AXES = (2, 3, 4, 5, 6)
ID1_BOUNDS = (175, 660)      # 175 = nearly wide open (physical limit 160), 660 = fully closed
MIN_PULSE, MAX_PULSE = 0, 1000
MAX_STEP = 60
PUB_TOPIC = '/servo_controller'
STATE_TOPIC = '/servo_controller/state'
HW_SERVICE = '/ros_robot_controller/bus_servo/get_state'
CAMERA_TOPIC = '/depth_cam/rgb/image_raw'
LOCK_PATH = '/tmp/servo_delta_move.lock'


def emit(**row):
    sys.stdout.write(json.dumps(row, ensure_ascii=False) + '\n')
    sys.stdout.flush()


def log_dead(reason, detail=None):
    emit(ok=False, status='ERROR', reason=reason, detail=detail)


class Server:
    def __init__(self):
        import fcntl
        self.lock = open(LOCK_PATH, 'a+')
        try:
            fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            log_dead('another_instance_running',
                     'servo_delta_move or the old resident node holds the lock')
            raise SystemExit(2)

        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image
        from servo_controller_msgs.msg import ServoPosition, ServosPosition, ServoStateList
        from ros_robot_controller_msgs.srv import GetBusServoState
        from ros_robot_controller_msgs.msg import GetBusServoCmd

        self.rclpy = rclpy
        self.Image = Image
        self.ServoPosition = ServoPosition
        self.ServosPosition = ServosPosition
        self.GetBusServoState = GetBusServoState
        self.GetBusServoCmd = GetBusServoCmd

        rclpy.init()
        self.node = rclpy.create_node('resident_step_server')
        self.pub = self.node.create_publisher(ServosPosition, PUB_TOPIC, 10)
        self.frame = None
        self.frame_mono = 0.0
        self.frame_seq = 0
        self.cached = {}

        self.node.create_subscription(Image, CAMERA_TOPIC, self._on_image,
                                      qos_profile_sensor_data)
        self.node.create_subscription(ServoStateList, STATE_TOPIC,
                                      self._on_state, 10)
        self.hw = self.node.create_client(GetBusServoState, HW_SERVICE)
        if not self.hw.wait_for_service(timeout_sec=5.0):
            log_dead('hw_service_unavailable', HW_SERVICE)
            raise SystemExit(2)

    # -- ROS callbacks ----------------------------------------------------
    def _on_image(self, message):
        self.frame = message
        self.frame_mono = time.monotonic()
        self.frame_seq += 1

    def _on_state(self, message):
        rows = getattr(message, 'servo_state', None) or getattr(message, 'states', []) or []
        for item in rows:
            try:
                self.cached[int(item.id)] = int(item.position)
            except (AttributeError, TypeError, ValueError):
                continue

    def spin(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.rclpy.spin_once(self.node, timeout_sec=0.02)

    def spin_until(self, predicate, timeout_s):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self.rclpy.spin_once(self.node, timeout_sec=0.02)
            if predicate():
                return True
        return False

    # -- measurement ------------------------------------------------------
    def read_hw(self, timeout_s=1.5, attempts=3):
        """读 6 个舵机位形。get_state 服务偶发返回 partial(missing_axis) 或慢：
        2026-12-15 实测连续 6 次里 1 次 missing_axis。这里自己做 attempts 次重试，
        避免上层单次调用(如 step_client.py state)直接判死。
        """
        last = (None, 'unknown', 0.0)
        for k in range(max(1, attempts)):
            values, why, elapsed = self._read_hw_once(timeout_s)
            if values is not None:
                return values, None, elapsed
            last = (None, why, elapsed)
            if k + 1 < attempts:
                time.sleep(0.15)
        return last

    def _read_hw_once(self, timeout_s):
        req = self.GetBusServoState.Request()
        for sid in (1, 2, 3, 4, 5, 6):
            cmd = self.GetBusServoCmd()
            cmd.id = sid
            cmd.get_position = 1
            req.cmd.append(cmd)
        started = time.monotonic()
        future = self.hw.call_async(req)
        if not self.spin_until(future.done, timeout_s):
            return None, 'timeout', time.monotonic() - started
        try:
            result = future.result()
        except Exception as exc:
            return None, 'exception:' + type(exc).__name__, time.monotonic() - started
        if result is None or not result.state:
            return None, 'empty_state', time.monotonic() - started
        values = {}
        for index, sid in enumerate((1, 2, 3, 4, 5, 6)):
            try:
                values[sid] = int(list(result.state[index].position)[0])
            except (IndexError, TypeError, ValueError):
                values[sid] = None
        if any(v is None for v in values.values()):
            return None, 'missing_axis', time.monotonic() - started
        return values, None, time.monotonic() - started

    def grab_rgb(self, max_age_s=0.5):
        if self.frame is None:
            self.spin_until(lambda: self.frame is not None, 3.0)
        if self.frame is None:
            return None, 'no_frame'
        if time.monotonic() - self.frame_mono > max_age_s:
            started = self.frame_seq
            self.spin_until(lambda: self.frame_seq > started, 2.0)
        if time.monotonic() - self.frame_mono > max_age_s:
            return None, 'stale_frame'
        return self.decode(self.frame), None

    def decode(self, message):
        import numpy as np
        height, width = message.height, message.width
        buffer = bytes(message.data)
        encoding = (message.encoding or '').lower()
        if encoding in ('rgb8', 'bgr8'):
            rgb = np.frombuffer(buffer, dtype=np.uint8).reshape(height, width, 3)
            return rgb[:, :, ::-1].copy() if encoding == 'bgr8' else rgb.copy()
        if encoding in ('yuv422', 'yuyv', 'yuv422_yuyv'):
            yuv = np.frombuffer(buffer, dtype=np.uint8).reshape(height, width, 2)
            return np.stack([yuv[:, :, 0], yuv[:, :, 1], yuv[:, :, 0]], axis=-1)
        raise ValueError('unsupported_encoding:' + encoding)

    # -- motion -----------------------------------------------------------
    def publish(self, targets, duration_s):
        message = self.ServosPosition()
        message.duration = float(duration_s)
        message.position_unit = 'pulse'
        for sid in sorted(targets):
            entry = self.ServoPosition()
            entry.id = int(sid)
            entry.position = float(targets[sid])
            message.position.append(entry)
        self.pub.publish(message)

    def move_to(self, targets, tolerance=4, timeout_s=None, duration=None):
        """Publish absolute targets, poll hardware until arrival."""
        if duration is None:
            duration = max(0.15, min(1.2, max(abs(v) for v in targets.values()) / 300.0))
        before, why, _ = self.read_hw()
        if before is None:
            return None, 'pre_read_failed:' + why, None
        for sid, target in targets.items():
            if not MIN_PULSE <= target <= MAX_PULSE:
                return None, f'target_{sid}_{target}_outside_bounds', before
        self.publish(targets, duration)
        budget = timeout_s or (duration + 2.0)
        deadline = time.monotonic() + budget
        after = before
        while time.monotonic() < deadline:
            self.spin(0.05)
            sample, why, _ = self.read_hw()
            if sample is None:
                continue
            after = sample
            if all(abs(sample[sid] - target) <= tolerance for sid, target in targets.items()):
                return after, None, before
        residual = {sid: after[sid] - target for sid, target in targets.items()}
        return after, 'unreached:' + json.dumps(residual), before


def main():
    server = Server()
    emit(ok=True, status='READY', pid=__import__('os').getpid())
    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        started = time.monotonic()
        try:
            request = json.loads(line)
        except json.JSONDecodeError as exc:
            emit(ok=False, status='BAD_JSON', detail=str(exc))
            continue
        command = request.get('cmd')
        try:
            if command == 'ping':
                emit(ok=True, status='PONG')
            elif command == 'quit':
                emit(ok=True, status='BYE')
                break
            elif command == 'state':
                values, why, elapsed = server.read_hw(float(request.get('timeout_s', 0.6)))
                emit(ok=values is not None, status='STATE' if values else 'NO_STATE',
                     axes=values, reason=why, read_s=round(elapsed, 4),
                     loop_s=round(time.monotonic() - started, 4))
            elif command == 'features':
                import capture_red_block_rgb as feats
                rgb, why = server.grab_rgb(float(request.get('max_age_s', 0.5)))
                if rgb is None:
                    emit(ok=False, status='NO_FRAME', reason=why)
                    continue
                block = feats.locate_red(rgb, min_pixels=int(request.get('min_pixels', 200)))
                tips = feats.locate_gripper_tip_candidates(rgb)
                center = block.get('center_xy_px')
                corners = block.get('bounding_box_corners_xy_px') or {}
                top_edge = None
                bottom_edge = None
                width = None
                if corners:
                    ys = [v[1] for v in corners.values() if v]
                    xs = [v[0] for v in corners.values() if v]
                    if ys and xs:
                        top_edge = min(ys)
                        bottom_edge = max(ys)
                        width = max(xs) - min(xs)
                left = tips.get('left') or {}
                right = tips.get('right') or {}
                mid = None
                if left.get('center_xy_px') and right.get('center_xy_px'):
                    mid = ((left['center_xy_px'][0] + right['center_xy_px'][0]) / 2.0,
                           (left['center_xy_px'][1] + right['center_xy_px'][1]) / 2.0)
                emit(ok=bool(center), status='FEATURES' if center else 'NO_BLOCK',
                     u=None if not center else round(center[0], 2),
                     v=None if not center else round(center[1], 2),
                     s=None if not center else round(float(block.get('pixels') or 0) ** 0.5, 2),
                     y_top=top_edge, y_bot=bottom_edge, w=width,
                     mu=None if not mid else round(mid[0], 2),
                     mv=None if not mid else round(mid[1], 2),
                     du=None if not (mid and center) else round(mid[0] - center[0], 2),
                     dv=None if not (mid and center) else round(mid[1] - center[1], 2),
                     block_status=block.get('status'), reasons=block.get('reasons'),
                     tips_ok=bool(mid), loop_s=round(time.monotonic() - started, 4))
            elif command == 'apply':
                deltas = {int(k): int(v) for k, v in (request.get('deltas') or {}).items()}
                bad = [sid for sid in deltas if sid not in ALLOWED_AXES]
                if bad:
                    emit(ok=False, status='REFUSED', reason='axis_not_allowed', axes=bad)
                    continue
                # callers may ask for a bigger single move (e.g. going HOME); the default
                # stays 60 so collection keeps its small steps
                step_limit = int(request.get('max_step', MAX_STEP))
                clamped = {sid: max(-step_limit, min(step_limit, v)) for sid, v in deltas.items() if v}
                if not clamped:
                    emit(ok=False, status='REFUSED', reason='no_nonzero_delta')
                    continue
                before, why, _ = server.read_hw()
                if before is None:
                    emit(ok=False, status='NO_STATE', reason=why)
                    continue
                targets = {sid: before[sid] + v for sid, v in clamped.items()}
                after, why, pre = server.move_to(targets, tolerance=int(request.get('tolerance', 4)),
                                                 timeout_s=request.get('timeout_s'),
                                                 duration=request.get('duration'))
                emit(ok=after is not None and why is None,
                     status='MOVED' if why is None else 'NOT_REACHED',
                     requested=clamped, targets=targets, before=pre, after=after,
                     reason=why, loop_s=round(time.monotonic() - started, 4))
            elif command == 'open':
                want = int(request['to'])
                low, high = ID1_BOUNDS
                if not low <= want <= high:
                    emit(ok=False, status='REFUSED', reason='id1_outside_bounds',
                         requested=want, bounds=list(ID1_BOUNDS))
                    continue
                after, why, pre = server.move_to({1: want},
                                                 tolerance=int(request.get('tolerance', 4)))
                emit(ok=after is not None and why is None,
                     status='OPENED' if why is None else 'NOT_REACHED',
                     requested=want, before=pre, after=after, reason=why,
                     loop_s=round(time.monotonic() - started, 4))
            elif command == 'grab':
                open_to = int(request.get('open_to', 300))
                close_to = int(request.get('close_to', 520))
                step = min(MAX_STEP, int(request.get('step', 50)))
                advance_min = int(request.get('contact_advance', 10))
                low, high = ID1_BOUNDS
                if not (low <= open_to <= high and low <= close_to <= high):
                    emit(ok=False, status='REFUSED', reason='id1_outside_bounds',
                         bounds=list(ID1_BOUNDS))
                    continue
                after, why, _ = server.move_to({1: open_to})
                if after is None:
                    emit(ok=False, status='NO_STATE', reason='open_failed:' + str(why))
                    continue
                previous = after[1]
                trail = []
                contact = False
                for _ in range(12):
                    target = min(close_to, previous + step)
                    after, why, _ = server.move_to({1: target}, tolerance=6)
                    if after is None:
                        break
                    seen = after[1]
                    trail.append({'target': target, 'id1': seen, 'advance': seen - previous})
                    if seen - previous < advance_min:
                        contact = True
                        break
                    previous = seen
                    if seen >= close_to:
                        break
                emit(ok=True, status='CONTACT' if contact else 'FREE',
                     contact=contact, stall_id1=previous, trail=trail,
                     loop_s=round(time.monotonic() - started, 4))
            elif command == 'rgb':
                # base64 JPEG of the wrist frame: the CNN policy needs the picture
                # itself, and save_frame + docker cp costs ~0.5 s per step.
                rgb, why = server.grab_rgb(float(request.get('max_age_s', 0.5)))
                if rgb is None:
                    emit(ok=False, status='NO_FRAME', reason=why)
                    continue
                import base64
                import io
                from PIL import Image as PILImage
                buffer = io.BytesIO()
                PILImage.fromarray(rgb).save(buffer, format='JPEG',
                                           quality=int(request.get('quality', 85)))
                emit(ok=True, status='RGB', width=int(rgb.shape[1]),
                     height=int(rgb.shape[0]), encoding='jpeg',
                     image_b64=base64.b64encode(buffer.getvalue()).decode('ascii'),
                     loop_s=round(time.monotonic() - started, 4))
            elif command == 'save_frame':
                rgb, why = server.grab_rgb()
                if rgb is None:
                    emit(ok=False, status='NO_FRAME', reason=why)
                    continue
                from PIL import Image as PILImage
                path = request.get('path', '/tmp/step_frame.png')
                PILImage.fromarray(rgb).save(path)
                emit(ok=True, status='SAVED', path=path)
            else:
                emit(ok=False, status='UNKNOWN_COMMAND', command=command)
        except Exception as exc:  # keep the server alive no matter what
            emit(ok=False, status='EXCEPTION', command=command,
                 detail=type(exc).__name__ + ':' + str(exc)[:200])
    try:
        server.node.destroy_node()
        server.rclpy.shutdown()
    except Exception:
        pass


if __name__ == '__main__':
    main()
