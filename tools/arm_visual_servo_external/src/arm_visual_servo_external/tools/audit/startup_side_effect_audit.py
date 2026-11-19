"""Pinned archived SDK startup audit with fake serial, never a live launcher.

Original Board construction uses a dormant test thread. Overlay uses an actual
Python thread and queue-only fake serial. ROS node startup calls are extracted
by AST and replayed on a fake Board; the ROS node is NOT imported/started.
RTS/DTR trace is Python assignment order, not physical/electrical verification.
"""
import ast
from contextlib import contextmanager
import hashlib
import importlib.util
import json
from pathlib import Path
import queue
import struct
import sys
import threading
import time
import types
from unittest.mock import patch

from arm_visual_servo_external.protocol.bounded_servo_readonly import BoundedServoReader, POSITION, encode_query
from arm_visual_servo_external.protocol.bus_owner import frame
from arm_visual_servo_external.protocol.sdk_overlay import make_overlay_class
from arm_visual_servo_external.protocol.static_owner import _PositionOnlyTransport

ARCHIVE = Path('/ws/docs/真机/tmp/data/servo_driver_candidate_v4/candidate/ros_robot_controller')
SDK = ARCHIVE / 'ros_robot_controller_sdk.py'
NODE = ARCHIVE / 'ros_robot_controller_node.py'
SDK_HASH = '796a0e1be543a1cc81b580db4526aad8c78c641ab24fd3220f5848bdf580141f'
NODE_HASH = 'c52c6fd77e2e4fb69431b45e1b601bf16bc17a9268fa5ab75c640ea3c237f093'


def _pinned(path, digest):
    data = Path(path).read_bytes()
    if hashlib.sha256(data).hexdigest() != digest:
        raise ValueError('archived source hash mismatch: ' + str(path))
    return data


def _board_call(call):
    return (isinstance(call, ast.Call) and isinstance(call.func, ast.Attribute)
            and isinstance(call.func.value, ast.Attribute)
            and isinstance(call.func.value.value, ast.Name)
            and call.func.value.value.id == 'self' and call.func.value.attr == 'board')


def node_board_inventory(node_path=NODE):
    data = _pinned(node_path, NODE_HASH)
    tree = ast.parse(data)
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef)
               and n.name == 'RosRobotController')
    init = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == '__init__')
    startup = []
    for n in sorted(ast.walk(init), key=lambda n: getattr(n, 'lineno', 0)):
        if _board_call(n):
            # No eval or arbitrary AST execution: known literal args only.
            startup.append({'method': n.func.attr, 'line': n.lineno,
                            'args': [ast.literal_eval(x) for x in n.args],
                            'kwargs': {x.arg: ast.literal_eval(x.value) for x in n.keywords}})
    callbacks = {}
    for method in cls.body:
        if isinstance(method, ast.FunctionDef) and method.name != '__init__':
            calls = [{'method': n.func.attr, 'line': n.lineno}
                     for n in ast.walk(method) if _board_call(n)]
            if calls:
                callbacks[method.name] = sorted(calls, key=lambda n: n['line'])
    return {'startup_board_calls': startup, 'callback_board_calls': callbacks,
            'ros_node_imported': False, 'ros_node_started': False,
            'analysis': 'direct self.board calls, not a complete dynamic call graph'}


def classify_frame(raw):
    raw = bytes(raw)
    if len(raw) < 5 or raw[:2] != b'\xaa\x55' or len(raw) != raw[3] + 5:
        raise ValueError('invalid wire envelope')
    from arm_visual_servo_external.protocol.sdk_overlay import checksum_crc8
    if checksum_crc8(raw[2:-1]) != raw[-1]:
        raise ValueError('invalid wire CRC')
    function, payload = raw[2], raw[4:-1]
    if function == 4 and payload == b'\x07\x01\x00':
        label = 'PWM_ID1_OFFSET_ZERO_WRITE_NOT_ARM_BUS_ID1'
    elif function == 3 and payload == bytes([1,4]) + b''.join(
            struct.pack('<Bf', i, 0.) for i in range(4)):
        label = 'FOUR_MOTOR_SPEED_ZERO_WRITE'
    elif (function == 5 and len(payload) == 2 and payload[0] == POSITION
          and type(payload[1]) is int and 1 <= payload[1] <= 6):
        label = 'BUS_SERVO_POSITION_QUERY'
    else:
        label = 'FORBIDDEN_IN_STATIC_OWNER'
    return {'hex': raw.hex(), 'function': function, 'payload_hex': payload.hex(), 'class': label}


class _TraceSerial:
    instances = []

    def __init__(self, device, baudrate, timeout):
        self.events = [{'event': 'serial_construct', 'device': device,
                        'baudrate': baudrate, 'timeout': timeout}]
        self.incoming = queue.Queue()
        self.is_open = False
        self.reply_enabled = False
        self.reject_writes = False
        self.timeout = timeout
        self.writes = []
        self.instances.append(self)

    def __setattr__(self, name, value):
        if name in ('rts', 'dtr', 'timeout', 'write_timeout') and 'events' in self.__dict__:
            self.events.append({'event': 'set_' + name, 'value': value})
        object.__setattr__(self, name, value)

    def setPort(self, name):
        if name != '/fake-startup-audit-only':
            raise ValueError('fixed fake port name only')
        self.events.append({'event': 'set_port', 'path': name})

    def open(self):
        self.events.append({'event': 'open_fake_port'})
        self.is_open = True

    def write(self, data):
        raw = bytes(data)
        self.events.append({'event': 'serial_write', 'hex': raw.hex()})
        self.writes.append(raw)
        if self.reject_writes:
            raise OSError('injected fake serial write failure')
        if self.reply_enabled:
            meta = classify_frame(raw)
            if meta['class'] != 'BUS_SERVO_POSITION_QUERY':
                raise AssertionError('static owner attempted non-position write')
            sid = raw[5]
            self.incoming.put(frame(5, struct.pack('<BBbh', sid, POSITION, 0, 500+sid)))
        return len(raw)

    def read(self):
        try:
            return self.incoming.get(timeout=self.timeout)
        except queue.Empty:
            return b''

    def cancel_read(self):
        self.events.append({'event': 'cancel_fake_read'})
        self.incoming.put(b'')

    def close(self):
        self.events.append({'event': 'close_fake_port'})
        self.is_open = False


class _DormantThread:
    def __init__(self, *args, **kwargs):
        pass

    def start(self):
        pass


@contextmanager
def _sdk_fake_environment(sdk_path):
    _pinned(sdk_path, SDK_HASH)  # Must pass before import/execute.
    fake = types.ModuleType('serial')
    # Each audit gets its own class-level instance list.
    class TraceSerial(_TraceSerial):
        instances = []
    fake.Serial = TraceSerial
    with patch.dict(sys.modules, {'serial': fake}):
        spec = importlib.util.spec_from_file_location('startup_fake_archived_sdk', sdk_path)
        sdk = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(sdk)
        yield sdk


def _original_board(sdk):
    # Scope patched dependency to imported SDK module only. Never monkeypatch
    # the global Python threading/time modules used by the actual overlay.
    sdk.threading = types.SimpleNamespace(Lock=threading.Lock, Thread=_DormantThread)
    sdk.time = types.SimpleNamespace(sleep=lambda _: None)
    return sdk.Board(device='/fake-startup-audit-only')


def run_audit(*, sdk_path=SDK, node_path=NODE):
    inventory = node_board_inventory(node_path)
    _pinned(sdk_path, SDK_HASH)
    with _sdk_fake_environment(sdk_path) as sdk:
        original = _original_board(sdk)
        try:
            bare = {'startup_writes': [classify_frame(x) for x in original.port.writes],
                    'serial_trace': list(original.port.events),
                    'receiver_thread_mode': 'dormant_test_thread'}
        finally:
            original.port.close()  # Test cleanup, NOT SDK graceful shutdown.

        node_board = _original_board(sdk)
        try:
            for item in inventory['startup_board_calls']:
                getattr(node_board, item['method'])(*item['args'], **item['kwargs'])
            ros_replay = {'startup_writes': [classify_frame(x) for x in node_board.port.writes],
                          'serial_trace': list(node_board.port.events),
                          'scope': 'AST-extracted Board call replay, no ROS node instantiated'}
        finally:
            node_board.port.close()

        # Use real threading and timing for the overlay lifecycle path.
        sdk.threading, sdk.time = threading, time
        overlay = make_overlay_class(sdk.Board)(device='/fake-startup-audit-only')
        try:
            startup_events = list(overlay.port.events)
            startup_writes = list(overlay.port.writes)
            overlay.port.reply_enabled = True
            overlay.enable_reception()
            transport = _PositionOnlyTransport(overlay.external_transport)
            reader = BoundedServoReader(transport.send_query, transport.receive,
                                        threading.Lock(), max_discard=1)
            results = [reader.read(sid, POSITION, timeout_s=.2) for sid in (6,5,4,3,2,1)]
            if any(r.status != 'matching_reply_received' for r in results):
                raise RuntimeError('fake six-query trace failed')
            query_writes = list(overlay.port.writes)
            blocked = []
            forbidden_calls = (
                ('PWM_offset_init', lambda: overlay.pwm_servo_set_offset(1,0)),
                ('motor_zero_init', lambda: overlay.set_motor_speed([[1,0],[2,0],[3,0],[4,0]])),
                ('arm_position', lambda: overlay.bus_servo_set_position(2.,[[6,501]])),
                ('arm_offset', lambda: overlay.bus_servo_set_offset(6,0)),
                ('arm_offset_save', lambda: overlay.bus_servo_save_offset(6)),
                ('arm_torque', lambda: overlay.bus_servo_enable_torque(6,True)),
                ('arm_stop', lambda: overlay.bus_servo_stop([6])),
                ('legacy_read', lambda: overlay.bus_servo_read_position(6)))
            for name, call in forbidden_calls:
                try:
                    call()
                except RuntimeError:
                    blocked.append(name)
                else:
                    raise AssertionError('legacy command unexpectedly accepted: ' + name)
            if overlay.port.writes != query_writes:
                raise AssertionError('blocked calls emitted bytes')
            overlay.close()
            writes_after_close = list(overlay.port.writes)
            try:
                overlay.external_transport.write(encode_query(6,POSITION), time.monotonic()+.1)
            except RuntimeError:
                post_close_blocked = True
            else:
                raise AssertionError('write after close accepted')
            overlay.close()
            external = {'startup_writes': [classify_frame(x) for x in startup_writes],
                        'startup_serial_trace': startup_events,
                        'all_serial_trace': list(overlay.port.events),
                        'six_position_queries': [classify_frame(x) for x in query_writes],
                        'blocked_legacy_paths': blocked,
                        'shutdown_additional_writes': len(writes_after_close)-len(query_writes),
                        'write_after_close_blocked': post_close_blocked,
                        'receiver_thread_exited': not overlay._external_thread.is_alive(),
                        'fake_port_closed': not overlay.port.is_open}
            if overlay.port.writes != query_writes:
                raise AssertionError('close path emitted bytes')
        finally:
            overlay.close()
    return {'schema': 'external-owner-startup-side-effects-v1',
            'sources': [{'path':str(sdk_path),'sha256':SDK_HASH},
                        {'path':str(node_path),'sha256':NODE_HASH},
                        {'path':str(Path(__file__).resolve().parents[2]/'protocol'/'sdk_overlay.py'),
                         'sha256':hashlib.sha256((Path(__file__).resolve().parents[2]/'protocol'/'sdk_overlay.py').read_bytes()).hexdigest()},
                        {'path':str(Path(__file__).resolve().parents[2]/'protocol'/'static_owner.py'),
                         'sha256':hashlib.sha256((Path(__file__).resolve().parents[2]/'protocol'/'static_owner.py').read_bytes()).hexdigest()}],
            'bare_sdk': bare, 'ros_startup_replay': ros_replay,
            'node_inventory': inventory, 'external_overlay': external,
            'physical_serial_opened': False, 'robot_contacted': False,
            'real_ros_started': False, 'physical_RTS_DTR_verified': False,
            'runtime_transition_ready': False,
            'limitations': ['RTS/DTR are Python assignments only, not an electrical trace',
                            'original SDK thread suppressed; overlay thread is real',
                            'node callback inventory is static, not a full ROS integration test',
                            'transport/port remain accessible; this is not a security sandbox',
                            'live fd exclusion and approved launcher remain required',
                            'this audit exercises position transport, not the full StaticReadOnce/journal runner',
                            'partial-constructor cleanup is tested separately with fake ports; supervisor must verify actual fd release',
                            'CRC errors latch overlay transport; hardware behavior is not validated by fake traces']}


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    args.output_dir.mkdir(mode=0o700, exist_ok=False)
    result = run_audit()
    (args.output_dir / 'result.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result, indent=2))
