"""Local subprocess lifecycle rehearsal. Regular-file fake bus ONLY.

No serial/SDK/ROS imports, device option, SSH, production signals or motion.
The parent observes fds of its own child, not all host processes. A passed
rehearsal is not serial exclusivity or hardware acceptance.
"""
from contextlib import ExitStack
import json
import os
from pathlib import Path
import select
import socket
import stat
import struct
import subprocess
import sys
import time

from arm_visual_servo_external.protocol.bounded_servo_readonly import BoundedServoReader, Packet, POSITION
from arm_visual_servo_external.runtime.journal import DurableJournal
from arm_visual_servo_external.runtime.owner_lock import CooperativeOwnerLock
from arm_visual_servo_external.runtime.process_identity import inspect_process, require_same_process
from arm_visual_servo_external.protocol.static_read_acceptance import audit_static_reads
from arm_visual_servo_external.runtime.session_ledger import SessionLedger
from arm_visual_servo_external.runtime.handover_preflight import evaluate as evaluate_handover_preflight

SCENARIOS = ('normal', 'read_timeout', 'wrong_id', 'worker_hang')


def _send(channel, row):
    data = json.dumps(row, allow_nan=False).encode() + b'\n'
    channel.sendall(data)


def _receive(channel, deadline):
    # Byte-at-a-time avoids buffered messages escaping the deadline/select.
    data = bytearray()
    while len(data) < 65536:
        remaining = deadline - time.monotonic()
        if remaining <= 0 or not select.select([channel], [], [], remaining)[0]:
            raise TimeoutError('child handshake/watchdog deadline')
        byte = channel.recv(1)
        if not byte:
            raise EOFError('child channel closed')
        if byte == b'\n':
            row = json.loads(data)
            if not isinstance(row, dict):
                raise ValueError('message object required')
            return row
        data.extend(byte)
    raise ValueError('oversized child message')


def child_file_fds(pid, expected):
    """Inspect own child's descriptors for one regular-file inode. Not global."""
    if not stat.S_ISREG(expected.st_mode):
        raise ValueError('fake regular file required')
    matches = []
    for entry in (Path('/proc') / str(pid) / 'fd').iterdir():
        try:
            info = entry.stat()
        except FileNotFoundError:
            continue  # An unrelated descriptor may disappear during observation.
        if (info.st_dev, info.st_ino) == (expected.st_dev, expected.st_ino):
            matches.append(int(entry.name))
    return sorted(matches)


class _FakeReadBus:
    def __init__(self, scenario):
        self.scenario = scenario
        self.pending = None
        self.queries = []

    def send_query(self, command, sid, deadline):
        self.queries.append(sid)
        if self.scenario == 'read_timeout':
            return
        time.sleep(.001)
        reply_id = 5 if self.scenario == 'wrong_id' else sid
        self.pending = Packet(struct.pack('<BBbh', reply_id, command, 0, 500 + sid),
                              time.monotonic())

    def receive(self, timeout):
        if self.pending is not None:
            packet, self.pending = self.pending, None
            return packet
        if timeout > 0:
            time.sleep(timeout)
        raise TimeoutError('fake queue has no reply')


def _reap_test_child(child):
    """Only accepts the Popen child created by this rehearsal, never a raw PID."""
    if child.poll() is None:
        child.terminate()
        try:
            child.wait(timeout=.5)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait(timeout=2)


def _worker_guard(event, args):
    # Accidental-access guard only, not a security sandbox.
    if event == 'open' and isinstance(args[0], (str, bytes, os.PathLike)):
        path = os.path.abspath(os.fsdecode(args[0]))
        if path == '/dev' or path.startswith('/dev/'):
            raise RuntimeError('fake worker forbids device opens')
    if event == 'import' and args[0].split('.')[0] in ('serial', 'rclpy', 'rospy'):
        raise RuntimeError('fake worker forbids serial/ROS imports')
    if event in ('socket.connect', 'socket.bind'):
        raise RuntimeError('fake worker forbids network endpoints')


def _worker(channel_fd, fake_path, scenario):
    """Private entry point: remains parked until parent verifies identity."""
    sys.addaudithook(_worker_guard)
    import threading
    channel = socket.socket(fileno=channel_fd)
    fake_fd = None
    try:
        _send(channel, {'event': 'parked', 'synthetic': True, 'hardware_io': False})
        if _receive(channel, time.monotonic() + 5).get('event') != 'open_fake_file':
            raise ValueError('startup handshake rejected')
        if not stat.S_ISREG(os.stat(fake_path, follow_symlinks=False).st_mode):
            raise ValueError('regular-file fake bus required before open')
        fake_fd = os.open(fake_path, os.O_RDONLY | os.O_NOFOLLOW | os.O_CLOEXEC | os.O_NONBLOCK)
        if not stat.S_ISREG(os.fstat(fake_fd).st_mode):
            raise ValueError('only regular-file fake bus accepted')
        _send(channel, {'event': 'fake_fd_opened'})
        if _receive(channel, time.monotonic() + 5).get('event') != 'read_fake_positions':
            raise ValueError('read handshake rejected')
        if scenario == 'worker_hang':
            time.sleep(60)  # Parent watchdog must terminate only this test child.
        bus = _FakeReadBus(scenario)
        reader = BoundedServoReader(bus.send_query, bus.receive, threading.Lock())
        for sequence, sid in enumerate((6, 5, 4, 3, 2, 1), 1):
            result = reader.read(sid, POSITION, timeout_s=.05)
            row = result.to_dict()
            row.update(sequence=sequence, command='position', synthetic=True,
                       hardware_io=False, offset_write=False, motion_write=False,
                       source='matching_hardware_reply')
            _send(channel, {'event': 'fake_read', 'record': row})
            if (result.status != 'matching_reply_received'
                    or result.discarded_packets != 0):
                break  # No retry and no remaining-axis reads.
        os.close(fake_fd)
        fake_fd = None
        _send(channel, {'event': 'fake_fd_closed', 'queries': bus.queries})
        # Stay parked so parent can inspect live process fds after close.
        if _receive(channel, time.monotonic() + 5).get('event') != 'exit':
            raise ValueError('exit handshake rejected')
    finally:
        if fake_fd is not None:
            os.close(fake_fd)
        channel.close()


def run_rehearsal(directory, *, scenario='normal', watchdog_s=.75,
                  bus_state=None, authorization_id='LOCAL-FAKE-ONLY'):
    """A supplied bus_state must be preprovisioned once and shared by sessions.

    Default creates session-local test state, explicitly not global protection.
    A caller cannot clear shared faults by changing the output directory.
    """
    if scenario not in SCENARIOS:
        raise ValueError('fixed fake scenario required')
    if type(watchdog_s) not in (int, float) or not .1 <= watchdog_s <= 3:
        raise ValueError('bounded test watchdog required')
    root = Path(directory).absolute()
    root.mkdir(mode=0o700, exist_ok=False)
    shared = bus_state is not None
    state = Path(bus_state) if shared else root / 'fake-bus-state'
    if not shared:
        SessionLedger.provision(state, bus_id='FAKE-REGULAR-FILE-BUS')
    with SessionLedger(state, bus_id='FAKE-REGULAR-FILE-BUS') as ledger:
        ledger.begin(session_id=str(root), authorization_id=authorization_id)
        try:
            result = _run_rehearsal(root, scenario=scenario, watchdog_s=watchdog_s,
                                    ledger=ledger, authorization_id=authorization_id)
        except BaseException as exc:
            ledger.finish(fault='rehearsal_interrupted:' + type(exc).__name__)
            raise
        ledger.finish(fault=result['fault'])
        result['ledger_scope'] = 'shared_fake_bus' if shared else 'session_local_test_only'
        result['authorization_consumed'] = True
        result['persistent_bus_fault'] = ledger.fault
        result['ledger_active_after_finish'] = ledger.active
        (root / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
        return result


def _run_rehearsal(directory, *, scenario='normal', watchdog_s=.75,
                   ledger, authorization_id):
    if scenario not in SCENARIOS:
        raise ValueError('fixed fake scenario required')
    if type(watchdog_s) not in (int, float) or not .1 <= watchdog_s <= 3:
        raise ValueError('bounded test watchdog required')
    root = Path(directory).absolute()
    # Parent wrapper already reserved this one-shot session and fsynced begin.
    fake_path = root / 'fake-bus.regular-file'
    fake_path.write_bytes(b'FAKE BUS: NO DEVICE IO\n')
    expected_file = fake_path.stat()
    journal = DurableJournal(root / 'journal', authorization_id='LOCAL-FAKE-ONLY',
                             boot_id=inspect_process(os.getpid()).boot_id)
    child = None
    channel = None
    records = []
    fault = None
    acceptance = None
    preflight = None
    closed_verified = False
    parked_no_fd = False
    queries = []
    try:
        # ExitStack reaps child before the cooperative lock is released,
        # including watchdog, channel and journal failure paths.
        with CooperativeOwnerLock(root) as owner_lock, ExitStack() as child_cleanup:
            channel, worker_channel = socket.socketpair()
            try:
                code = ('from arm_visual_servo_external.tools.fake.fake_owner_lifecycle import _worker; import sys; '
                        '_worker(int(sys.argv[1]),sys.argv[2],sys.argv[3])')
                env = os.environ.copy()
                env['PYTHONPATH'] = str(Path(__file__).resolve().parents[3])
                env['PYTHONDONTWRITEBYTECODE'] = '1'
                child = subprocess.Popen([sys.executable, '-c', code,
                                          str(worker_channel.fileno()), str(fake_path), scenario],
                                         pass_fds=(worker_channel.fileno(),), env=env,
                                         stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                                         stderr=subprocess.DEVNULL)
                child_cleanup.callback(_reap_test_child, child)
            finally:
                worker_channel.close()
            if _receive(channel, time.monotonic() + 3).get('event') != 'parked':
                raise ValueError('child not parked')
            identity = inspect_process(child.pid)
            parked_no_fd = not child_file_fds(child.pid, expected_file)
            if not parked_no_fd:
                raise RuntimeError('fake bus opened before startup permit')
            journal.append('parked_identity_verified', {'pid': identity.pid,
                           'start_ticks': identity.start_ticks, 'no_fake_fd': True})
            require_same_process(identity)
            # Scoped fake evidence: parent observes own child only. This is
            # deliberately not global serial-fd proof.
            preflight = evaluate_handover_preflight(
                boot_id=identity.boot_id, session_id=str(root),
                original_identity={'pid':999999,'start_ticks':1,'boot_id':identity.boot_id,
                                   'argv_sha256':'1'*64,'module_sha256':'2'*64,'exe_sha256':'3'*64},
                upstream_identities=[], remaining_original_pids=[],
                fd_audit={'scan_complete':True,'owners':[],
                          'serial_exclusivity_proven':False,'observation_is_atomic':False,
                          'scope':'fake-child-only'},
                lock_status=owner_lock.verify(),
                ledger_status=ledger.active_evidence(session_id=str(root),
                                                     authorization_id=authorization_id),
                mode='static_read_only', live_action_enabled=False,
                external_owner={'pid':identity.pid,'start_ticks':identity.start_ticks,
                                'boot_id':identity.boot_id,'argv_sha256':identity.argv_sha256,
                                'module_sha256':'4'*64,'exe_sha256':identity.exe_sha256},
                policy_phase='STATIC_START_AUTHORIZED')
            journal.append('preflight_evidence_scope', {
                'synthetic': True, 'hardware_io': False,
                'original_owner_identity': 'modeled_fixture_not_a_stopped_vendor_driver',
                'fd_audit': 'scoped_own_child_fd_observation_not_global',
                'external_identity': 'observed_parked_test_child',
                'ledger': 'locked_current_fake_session'})
            journal.append('handover_preflight', preflight)
            if not preflight['accepted'] or not preflight['static_reads_allowed']:
                raise RuntimeError('handover_preflight_hold:' + ';'.join(preflight['reasons']))
            journal.append('fake_open_permit', {'synthetic': True, 'hardware_io': False,
                           'preflight_static_only': True})
            # Recheck after fsync latency, immediately before releasing child.
            require_same_process(identity)
            owner_lock.verify()
            ledger.active_evidence(session_id=str(root), authorization_id=authorization_id)
            if child_file_fds(child.pid, expected_file):
                raise RuntimeError('fake fd appeared before open handshake')
            _send(channel, {'event': 'open_fake_file'})
            if _receive(channel, time.monotonic() + watchdog_s).get('event') != 'fake_fd_opened':
                raise ValueError('fake file open not observed')
            require_same_process(identity)
            if len(child_file_fds(child.pid, expected_file)) != 1:
                raise RuntimeError('expected exactly one fake-file fd in child')
            journal.append('fake_child_fd_verified', {'child_fd_count': 1})
            _send(channel, {'event': 'read_fake_positions'})
            deadline = time.monotonic() + watchdog_s
            while True:
                message = _receive(channel, deadline)
                if message.get('event') == 'fake_fd_closed':
                    queries = message['queries']
                    break
                if message.get('event') != 'fake_read':
                    raise ValueError('unexpected worker message')
                row = message['record']
                row.update(boot_id=identity.boot_id, owner_pid=identity.pid,
                           session_id=root.name)
                journal.append('synthetic_position_result', row)
                records.append(row)
            require_same_process(identity)
            closed_verified = not child_file_fds(child.pid, expected_file)
            if not closed_verified:
                raise RuntimeError('fake file fd still held after close')
            journal.append('fake_fd_release_verified', {'no_child_fake_fd': True})
            acceptance = audit_static_reads(records, boot_id=identity.boot_id,
                                            owner_pid=identity.pid, session_id=root.name)
            # Gate is structural only: synthetic records NEVER qualify hardware.
            journal.append('synthetic_structural_audit', acceptance)
            if not acceptance['accepted']:
                fault = 'synthetic_static_read_failed_no_retry'
            _send(channel, {'event': 'exit'})
            child.wait(timeout=watchdog_s)
            if child.returncode != 0:
                raise RuntimeError('worker exited unsuccessfully')
            if fault:
                journal.append('latched_fault', {'reason': fault, 'restart_allowed': False})
            else:
                journal.append('rehearsal_completed', {'hardware_acceptance': False})
    except Exception as exc:
        fault = type(exc).__name__ + ': ' + str(exc)
        try:
            journal.append('latched_fault', {'reason': fault, 'restart_allowed': False})
        except Exception:
            pass  # Failed journal remains forbidden; no execution recovery.
    finally:
        # This function created the child. Never signal an arbitrary PID.
        if child is not None:
            _reap_test_child(child)
        if channel is not None:
            channel.close()
        journal.close()
    inspection = DurableJournal.inspect(root / 'journal')
    result = {'schema': 'external-owner-fake-lifecycle-v1', 'scenario': scenario,
              'status': 'HOLD' if fault else 'FAKE_REHEARSAL_PASSED', 'fault': fault,
              'synthetic': True, 'hardware_io': False, 'robot_contacted': False,
              'child_device_guard_enabled': True, 'lock_scope': 'temporary_rehearsal_only',
              'global_serial_fd_scan_performed': False,
              'hardware_acceptance': False, 'motion_sent': False,
              'parked_before_fake_open': parked_no_fd,
              'handover_preflight': preflight,
              'preflight_scope': 'synthetic_original_owner_and_scoped_child_fd_only',
              'production_preflight_passed': False,
              'fake_fd_closed_verified': closed_verified,
              'worker_exited': child is not None and child.poll() is not None,
              'queries': queries, 'records_received': len(records),
              'structural_audit': acceptance, 'journal_integrity_valid': inspection['integrity_valid'],
              'journal_events': [r['event'] for r in inspection['records']],
              'restart_allowed': False, 'old_driver_auto_resume': False}
    return result


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--scenario', choices=SCENARIOS, default='normal')
    args = parser.parse_args()
    print(json.dumps(run_rehearsal(args.output_dir, scenario=args.scenario), indent=2))
