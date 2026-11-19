"""End-to-end static control-plane rehearsal: Unix socket + regular-file fake bus.

No SSH, ROS, serial import, /dev access, signals, or physical process control.
The Owner is a local test thread (NOT a supervised production process).
Synthetic provenance remains true at every layer.
"""
import json
import os
from pathlib import Path
import socket
import stat
import tempfile
import threading
import io
from types import SimpleNamespace
from unittest.mock import patch

from arm_visual_servo_external.remote.openssh_transport import OpenSSHContainerTransport

from arm_visual_servo_external.remote.live_launcher_contract import (
    RemoteLauncherSpec, RemoteStaticCoordinator,
)
from arm_visual_servo_external.remote.owner_socket_rpc import call_owner
from arm_visual_servo_external.remote.remote_control_helper import (
    DEVICE, PROTOCOL, StateStore, StaticControlHelper, read_request,
)

READ_ORDER = (6, 5, 4, 3, 2, 1)


def _identity(pid):
    return {'pid': pid, 'start_ticks': 100 + pid, 'boot_id': 'FAKE-BOOT',
            'argv_sha256': 'a'*64, 'module_sha256': 'b'*64,
            'exe_sha256': 'c'*64}


class FakeSocketOwner:
    """Parked local socket server; owns only a private regular file after OPEN."""
    def __init__(self, root, *, fail_id=None):
        self.root = Path(root)
        info=self.root.lstat()
        if (not stat.S_ISDIR(info.st_mode) or info.st_uid != os.geteuid()
                or info.st_mode & 0o077):
            raise ValueError('private_fake_owner_directory_required')
        self.path = self.root / 'owner.sock'
        self.bus = self.root / 'fake-bus.regular-file'
        fd=os.open(self.bus,os.O_CREAT|os.O_EXCL|os.O_WRONLY|os.O_NOFOLLOW|os.O_CLOEXEC,0o600)
        try:
            if os.write(fd,b'FAKE ONLY\n') != len(b'FAKE ONLY\n'):
                raise OSError('partial_fake_bus_write')
            os.fsync(fd)
        finally:os.close(fd)
        self.fail_id = fail_id
        self.fd = None
        self.next_index = 0
        self.fault = None
        self.receiver = None
        self.receiver_stop = threading.Event()
        self.ready = threading.Event()
        self.thread = threading.Thread(target=self._serve, name='fake-owner-socket')
        self.server = None
        self.errors = []
        self.wire_ids = []

    def start(self):
        self.thread.start()
        if not self.ready.wait(2):
            raise RuntimeError('fake_owner_park_timeout')
        if self.errors:
            raise RuntimeError('fake_owner_start_failed')

    def _serve(self):
        try:
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as server:
                self.server = server
                server.bind(str(self.path))
                os.chmod(self.path, 0o600)
                server.listen(1)
                server.settimeout(.5)
                self.ready.set()
                while True:
                    try:
                        conn, _ = server.accept()
                    except socket.timeout:
                        continue
                    with conn:
                        conn.settimeout(1.)
                        with conn.makefile('rb') as stream:
                            raw = stream.readline(65537)
                        try:
                            if not raw.endswith(b'\n') or len(raw) > 65536:
                                raise ValueError('invalid_fake_rpc')
                            row = self._handle(json.loads(raw))
                        except Exception as exc:
                            self.fault = self.fault or type(exc).__name__ + ':' + str(exc)
                            row = {'ok': False, 'fault': self.fault}
                        conn.sendall((json.dumps(row, allow_nan=False)+'\n').encode())
                        if isinstance(row, dict) and row.get('closed') is True:
                            break
        except BaseException as exc:
            self.errors.append(type(exc).__name__ + ':' + str(exc))
            self.ready.set()
        finally:
            if self.fd is not None:
                os.close(self.fd)
                self.fd = None
            try:
                self.path.unlink()
            except FileNotFoundError:
                pass

    def _handle(self, row):
        if row.get('action') == 'status':
            return {'ok': True, 'parked': self.fd is None,
                    'fd_open': self.fd is not None, 'identity': _identity(23456)}
        if row.get('action') == 'open':
            if self.fd is not None or self.fault or self.next_index:
                raise RuntimeError('fake_open_not_allowed')
            if self.bus != self.root / 'fake-bus.regular-file':
                raise RuntimeError('fake_bus_path_changed')
            info = self.bus.lstat()
            if not stat.S_ISREG(info.st_mode) or info.st_nlink != 1 or info.st_uid != os.geteuid():
                raise RuntimeError('fake_regular_file_required')
            fd = os.open(self.bus, os.O_RDONLY | os.O_NOFOLLOW | os.O_CLOEXEC | os.O_NONBLOCK)
            opened = os.fstat(fd)
            if not stat.S_ISREG(opened.st_mode) or (opened.st_dev, opened.st_ino) != (info.st_dev, info.st_ino):
                os.close(fd)
                raise RuntimeError('fake_bus_changed_during_open')
            self.fd = fd
            self.receiver = threading.Thread(target=self.receiver_stop.wait,
                                             name='fake-receiver')
            self.receiver.start()
            return {'ok': True, 'opened': True, 'identity': _identity(23456)}
        if row.get('action') == 'read_position_once':
            sid, sequence = row.get('servo_id'), row.get('sequence')
            if (self.fd is None or self.fault or type(sequence) is not int
                    or sequence != self.next_index+1 or sequence > 6
                    or sid != READ_ORDER[self.next_index]):
                raise RuntimeError('fake_read_order_invalid')
            self.next_index += 1  # consume before synthetic result; never retry
            self.wire_ids.append(sid)
            if sid == self.fail_id:
                self.fault = 'injected_read_failure_no_retry'
                return {'ok': False, 'fault': self.fault}
            return {'ok': True, 'servo_id': sid, 'position': 600+sid,
                    'status': 'matching_reply_received',
                    'source': 'synthetic_simulated_reply', 'synthetic': True,
                    'wire_id_command_matched': True, 'target_cache_used': False,
                    'automatic_retry_allowed': False}
        if row.get('action') == 'close':
            if self.fd is not None:
                os.close(self.fd)
                self.fd = None
            if self.receiver is not None:
                self.receiver_stop.set()
                self.receiver.join(timeout=1.)
            return {'ok': True, 'closed': True, 'thread_exited':
                    self.receiver is None or not self.receiver.is_alive()}
        raise ValueError('fake_owner_action_invalid')

    def request(self, row):
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
            client.settimeout(2.)
            client.connect(str(self.path))
            client.sendall((json.dumps(row, allow_nan=False)+'\n').encode())
            with client.makefile('rb') as stream:
                raw = stream.readline(65537)
        if not raw or not raw.endswith(b'\n') or len(raw) > 65536:
            raise RuntimeError('fake_owner_response_invalid')
        result = json.loads(raw)
        if not isinstance(result, dict):
            raise RuntimeError('fake_owner_response_not_object')
        return result

    def stop(self):
        if self.thread.is_alive():
            try:
                self.request({'action': 'close'})
            except Exception:
                pass
            self.thread.join(timeout=2.)
        if self.thread.is_alive() or self.fd is not None:
            raise RuntimeError('fake_owner_cleanup_unverified')


class FakeHostOps:
    synthetic = True
    def __init__(self, owner, *, scan_gap=False, close_gap=False,
                 fail_quiesce=False, fail_park=False, fail_close=False):
        self.owner = owner
        self.scan_gap = scan_gap
        self.close_gap = close_gap
        self.fail_quiesce = fail_quiesce
        self.fail_park = fail_park
        self.fail_close = fail_close
        self.calls = []
        self.original_quiesced = False
        self.owner_started = False
        self.close_verified = False

    def verify_target(self):
        self.calls.append('verify_target')
        return {'target_verified': True, 'boot_id': 'FAKE-BOOT'}

    def observe_original_owner(self, device, boot):
        self.calls.append('observe_original_owner')
        return {'identity_valid': True, 'original_owner': _identity(12345),
                'upstream': []}

    def quiesce_original_and_upstream(self, original):
        self.calls.append('quiesce_original_and_upstream')
        if self.fail_quiesce:
            raise TimeoutError('injected_quiesce_timeout')
        self.original_quiesced = True
        return {'quiesced': True, 'respawn_absent': True}

    def verify_global_fd_clear(self, device, boot):
        self.calls.append('verify_global_fd_clear')
        return {'scan_complete': not self.scan_gap,
                'owners': [] if self.owner.fd is None else [{'pid': 23456}],
                'observation_is_atomic': False,
                'scope': 'fake_regular_file_only'}

    def launch_external_parked(self, session):
        self.calls.append('launch_external_parked')
        if self.fail_park:
            raise TimeoutError('injected_park_timeout')
        self.owner.start()
        self.owner_started = True
        status = call_owner({'action': 'status'}, socket_path=self.owner.path)
        return {'parked': status['parked'], 'fd_open': status['fd_open'],
                'identity': status['identity']}

    def verify_parked_instance(self, owner, boot):
        self.calls.append('verify_parked_instance')
        status = call_owner({'action': 'status'}, socket_path=self.owner.path)
        return {'same_instance': status['identity'] == owner,
                'fd_open': status['fd_open']}

    def open_owner_once(self, owner, authorization, session):
        self.calls.append('open_owner_once')
        return call_owner({'action': 'open'}, socket_path=self.owner.path)

    def observe_external_owner(self, device, owner, boot):
        self.calls.append('observe_external_owner')
        return {'owner_count': 1 if self.owner.fd is not None else 0,
                'owner_session': 'FAKE-SESSION',
                'identity_valid': self.owner.thread.is_alive() and owner == _identity(23456)}

    def read_position_once(self, owner, sid, sequence, session):
        self.calls.append(('read_position_once', sid, sequence))
        return call_owner({'action': 'read_position_once',
                           'servo_id': sid, 'sequence': sequence},
                          socket_path=self.owner.path)

    def close_owner_and_verify(self, owner, device, boot):
        self.calls.append('close_owner_and_verify')
        if self.fail_close:
            raise TimeoutError('injected_close_timeout')
        row = call_owner({'action': 'close'}, socket_path=self.owner.path)
        self.owner.thread.join(timeout=2.)
        self.close_verified = (row.get('thread_exited') is True
                               and self.owner.fd is None
                               and not self.owner.thread.is_alive())
        return {'thread_exited': row.get('thread_exited') is True and not self.close_gap,
                'fd_clear': self.owner.fd is None and not self.close_gap,
                'process_exited': not self.owner.thread.is_alive() and not self.close_gap}


class FakeControlAdapter:
    """Synthetic coordinator adapter using real control helper and socket RPC."""
    synthetic = True
    def __init__(self, helper, *, authorization_id='FAKE-AUTH',
                 session_id='FAKE-SESSION', transport=None):
        self.helper = helper
        self.transport = transport
        self.authorization_id = authorization_id
        self.session_id = session_id
        self.calls = []

    def _request(self, action, **kwargs):
        request = {'protocol': PROTOCOL, 'action': action,
                   'authorization_id': self.authorization_id,
                   'session_id': self.session_id,
                   'device_path': DEVICE, 'mode': 'static_read_only', **kwargs}
        wire = (json.dumps(request, sort_keys=True, separators=(',',':'),
                           allow_nan=False)+'\n').encode()
        if len(wire) > 65536:
            raise ValueError('fake_ssh_request_oversized')
        decoded = json.loads(wire)
        if self.transport is None:
            result = self.helper.handle(decoded)
        else:
            result = self.transport.request(
                '/tmp/aurora_static_owner_remote_helper.py', decoded)
        result = json.loads(json.dumps(result, sort_keys=True, allow_nan=False))
        if result.get('protocol') != PROTOCOL or result.get('synthetic') is not True:
            raise RuntimeError('fake_control_provenance_mismatch')
        self.calls.append((action, result))
        return result

    def verify_target(self, env, config):
        return self._request('verify_target', config_path=config).get('target_verified') is True
    def observe_original_owner(self, device):
        r = self._request('observe_original_owner')
        return {'valid': r.get('identity_valid') is True,
                'identity': r.get('identity'), 'upstream': r.get('upstream')}
    def quiesce_original_and_upstream(self, original):
        return self._request('quiesce_original_and_upstream').get('quiesced') is True
    def verify_global_fd_clear(self, device):
        r = self._request('verify_global_fd_clear')
        return r.get('scan_complete') is True and r.get('owners') == []
    def launch_external_parked(self, session):
        return self._request('launch_external_parked').get('parked') is True
    def authorize_external_open(self, authorization):
        return self._request('authorize_external_open').get('open_authorized') is True
    def observe_external_owner(self, device):
        r = self._request('observe_external_owner')
        return r.get('owner_count') == 1 and r.get('owner_session') == self.session_id
    def read_position_once(self, sid, sequence):
        return self._request('read_position_once', servo_id=sid, sequence=sequence)
    def close_external_and_verify(self, device):
        r = self._request('close_external_and_verify')
        return (r.get('ok') is True and r.get('thread_exited') is True
                and r.get('fd_clear') is True and r.get('process_exited') is True)


def run_fake_chain(directory, *, fail_id=None, scan_gap=False, close_gap=False):
    """Single-use local fake session; zero robot/device/SSH access."""
    root = Path(directory)
    root.mkdir(mode=0o700, exist_ok=False)
    owner = FakeSocketOwner(root, fail_id=fail_id)
    host = FakeHostOps(owner, scan_gap=scan_gap, close_gap=close_gap)
    helper = StaticControlHelper(host, store=StateStore(root/'state'), synthetic=True)
    ssh_commands = []

    def fake_runner(argv, *, input, env, **kwargs):
        # Runner substitutes ONLY for subprocess.run. No SSH executable runs.
        if (argv[0] != '/fake/sshpass' or argv[2] != '/fake/ssh'
                or 'StrictHostKeyChecking=yes' not in argv
                or argv[-2] != 'fake-user@invalid'
                or argv[-1] != 'python3 /tmp/aurora_static_owner_remote_helper.py'
                or env.get('SSHPASS') != 'FAKE-ONLY'):
            raise RuntimeError('fake_ssh_command_boundary_invalid')
        ssh_commands.append('fake_ssh_command')
        row = helper.handle(read_request(io.BytesIO(input.encode())))
        return SimpleNamespace(returncode=0, stdout=json.dumps(row), stderr='')

    transport = OpenSSHContainerTransport(runner=fake_runner)
    transport._target = 'fake-user@invalid'  # No config/credentials read.
    transport._password = 'FAKE-ONLY'
    adapter = FakeControlAdapter(helper, transport=transport)
    coordinator = RemoteStaticCoordinator(
        RemoteLauncherSpec(authorization_id='FAKE-AUTH',
                           session_id='FAKE-SESSION'), adapter)
    try:
        with patch('arm_visual_servo_external.remote.openssh_transport.shutil.which',
                   side_effect=lambda name: '/fake/' + name):
            result = coordinator.run()
    finally:
        transport.close()
        if host.owner_started:
            owner.stop()
    with helper.store.locked():
        state = helper.store.load()
    accepted = (result['accepted'] is True and result['close_verified'] is True
                and state.phase == 'CLOSED' and state.close_verified is True
                and state.read_index == 6 and state.pending_read_id is None
                and host.close_verified is True and owner.wire_ids == list(READ_ORDER)
                and not owner.errors and not owner.thread.is_alive())
    return {'status': 'FAKE_REMOTE_STATIC_CHAIN_PASSED' if accepted
            else 'HOLD', 'fault': result['fault'] or (None if accepted else 'fake_chain_close_or_state_unverified'), 'synthetic': True,
            'robot_contacted': False, 'physical_serial_opened': False,
            'motion_sent': False, 'remote_connected': False,
            'queries': list(owner.wire_ids), 'control_phase': state.phase,
            'read_index': state.read_index, 'pending_read_id': state.pending_read_id,
            'control_fault': state.fault,
            'close_verified': state.close_verified and host.close_verified,
            'fake_owner_physically_closed': host.close_verified,
            'owner_exited': not owner.thread.is_alive() if host.owner_started else True,
            'control_actions': list(host.calls), 'coordinator': result,
            'fake_ssh_commands': len(ssh_commands),
            'ssh_executable_launched': False}


__all__ = ['FakeControlAdapter', 'FakeHostOps', 'FakeSocketOwner',
           'run_fake_chain']
