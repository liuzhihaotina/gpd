"""Single-owner bounded bus adapter; no ROS, serial import or device open.

Wrap an exclusively owned Board via sdk_overlay.make_overlay_class only after
an independently authorized transition. Measured pulses != physical TCP pose.
"""
from dataclasses import asdict, dataclass
import math
import struct
import threading
import time
from arm_visual_servo_external.protocol.bounded_servo_readonly import BoundedServoReader, POSITION


def frame(function, payload):
    payload = bytes(payload)
    if len(payload) > 255:
        raise ValueError('oversized payload')
    body = bytes((function, len(payload))) + payload
    crc = 0
    for byte in body:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8C if crc & 1 else 0)
    return b'\xaa\x55' + body + bytes((crc,))


def movement_frame(targets, duration_s):
    if not targets or not set(targets).issubset({3, 4, 5, 6}):
        raise ValueError('only upstream arm ID3..6; no wrist/gripper/torque')
    if (type(duration_s) not in (int, float) or not math.isfinite(duration_s)
            or not 1 <= duration_s <= 8):
        raise ValueError('duration must be finite1..8seconds')
    payload = bytearray(struct.pack('<BHB', 1, round(duration_s * 1000), len(targets)))
    for sid, value in sorted(targets.items(), reverse=True):
        if type(sid) is not int or type(value) is not int or not 0 <= value <= 1000:
            raise ValueError('integer unicast IDs and pulses required')
        payload.extend(struct.pack('<BH', sid, value))
    return frame(5, payload)


@dataclass(frozen=True)
class Sample:
    servo_id: int
    value: int
    sent_monotonic: float
    received_monotonic: float
    source: str = 'matching_hardware_reply'
    hardware_sample_freshness_proven: bool = False


@dataclass(frozen=True)
class Snapshot:
    samples: tuple
    started_monotonic: float
    finished_monotonic: float

    def values(self):
        return {s.servo_id: s.value for s in self.samples}

    def to_dict(self):
        return asdict(self)


class BusOwner:
    """Serial writes and read transactions share one operation lock.

    transport.write(frame, absolute_deadline) and receive(timeout) MUST honor
    deadlines. Python cannot cancel an arbitrary blocking transport callback.
    No worker, poll thread, implicit retry, reset, or target cache fallback.
    """
    def __init__(self, transport, *, clock=time.monotonic, max_step=3,
                 max_cumulative=12, max_moves=4, session_s=60., journal=None):
        for value, name in ((max_step, 'max_step'), (max_cumulative, 'max_cumulative'),
                            (max_moves, 'max_moves')):
            if type(value) is not int or value < 1:
                raise ValueError(name)
        if not math.isfinite(session_s) or not 1 <= session_s <= 600:
            raise ValueError('session_s')
        self.transport, self.clock = transport, clock
        self.journal = journal
        self.operation_lock = threading.Lock()
        self.reader = BoundedServoReader(transport.send_query, transport.receive,
                                         threading.Lock(), clock=clock)
        self.max_step, self.max_cumulative, self.max_moves = max_step, max_cumulative, max_moves
        self.expires = clock() + session_s
        self.fault = None
        self.moves = 0
        self.cumulative = 0
        self.events = []
        self._latest = None
        self._permit = None
        self._motion_until = 0.
        self._pending_targets = {}
        self._accepted_snapshots = []
        if self.journal is not None:
            self.journal.claim_owner()

    def _record(self, event, data):
        if self.journal is None:
            raise RuntimeError('durable journal required for live permission')
        try:
            return self.journal.append(event, data)
        except BaseException:
            self.fault = 'journal_unavailable'
            self._permit = None
            raise

    def _check(self):
        if self.fault:
            raise RuntimeError('latched: ' + self.fault)
        if self.clock() >= self.expires:
            self.fault = 'session_expired'
            raise RuntimeError(self.fault)

    def _acquire(self):
        self._check()
        if not self.operation_lock.acquire(timeout=.1):
            raise RuntimeError('bus operation busy; no request sent')
        try:
            self._check()
        except BaseException:
            self.operation_lock.release()
            raise

    def _snapshot_locked(self):
        self._check()
        start = self.clock()
        rows = []
        self._permit = None
        self._latest = None
        try:
            for sid in (6, 5, 4, 3, 2, 1):
                self._check()
                result = self.reader.read(sid, POSITION, timeout_s=min(.3, self.expires-self.clock()))
                self.events.append({'type': 'read', **result.to_dict()})
                now = self.clock()
                if (result.status != 'matching_reply_received' or result.target_cache_used
                        or not result.wire_id_command_matched or result.discarded_packets != 0
                        or type(result.value) is not int or not 0 <= result.value <= 1000
                        or result.sent_monotonic is None or result.received_monotonic is None
                        or not start <= result.sent_monotonic < result.received_monotonic <= now):
                    raise RuntimeError('invalid_read_ID' + str(sid))
                rows.append(Sample(sid, result.value, result.sent_monotonic,
                                   result.received_monotonic))
            snapshot = Snapshot(tuple(rows), start, self.clock())
            if snapshot.finished_monotonic-start > .8:
                raise RuntimeError('snapshot_span_exceeded')
            if self.journal is not None:
                self._record('hardware_snapshot', snapshot.to_dict())
                if self.clock()-start > .8:
                    raise RuntimeError('snapshot_stale_after_journal')
            self._latest = snapshot
            self._accepted_snapshots = (self._accepted_snapshots+[snapshot])[-4:]
            return snapshot
        except BaseException as exc:
            self.fault = str(exc)
            raise

    def snapshot(self):
        self._acquire()
        try:
            return self._snapshot_locked()
        finally:
            self.operation_lock.release()

    def _fresh(self, snapshot):
        if snapshot is not self._latest or len(snapshot.samples) != 6:
            raise ValueError('only owner latest measured snapshot accepted')
        now = self.clock()
        if any(not 0 <= now-s.received_monotonic <= .8 for s in snapshot.samples):
            raise ValueError('hardware state stale')

    def arm_once(self, *, live_enabled, runtime_identity_verified,
                 exclusive_owner_verified, publishers_quiesced, clearance_verified):
        """Explicit, one-use permission. Not evidence these assertions are true.

        Runtime safety supervisor must establish these from authorized preflight,
        not from a cached ROS message or an untrusted request flag.
        """
        self._acquire()
        try:
            self._permit = None
            flags = (live_enabled, runtime_identity_verified, exclusive_owner_verified,
                     publishers_quiesced, clearance_verified)
            if any(x is not True for x in flags):
                raise ValueError('live motion disabled or preflight incomplete')
            if self._latest is None:
                raise ValueError('measured snapshot required')
            self._fresh(self._latest)
            if self.clock() < self._motion_until:
                raise ValueError('prior motion interval not elapsed')
            if self._pending_targets:
                raise ValueError('prior target arrival not yet confirmed')
            self._record('one_use_permission', {'snapshot_finished': self._latest.finished_monotonic,
                         'motion_index': self.moves, 'expires': self.clock()+.5})
            self._check()
            self._fresh(self._latest)
            self._permit = (self._latest, self.clock()+.5)
        finally:
            self.operation_lock.release()

    def step(self, snapshot, deltas, *, duration_s=2.):
        self._acquire()
        try:
            self._fresh(snapshot)
            if (self._permit is None or self._permit[0] is not snapshot
                    or self.clock() > self._permit[1]):
                raise ValueError('no fresh one-use motion permit')
            self._permit = None
            if not deltas or any(type(i) is not int or i not in (3, 4, 5, 6)
                                 or type(d) is not int or not 0 < abs(d) <= self.max_step
                                 for i, d in deltas.items()):
                raise ValueError('upstream integer small deltas only')
            cost = sum(abs(d) for d in deltas.values())
            if self.moves >= self.max_moves or self.cumulative+cost > self.max_cumulative:
                raise ValueError('motion budget exceeded')
            targets = {i: snapshot.values()[i]+d for i, d in deltas.items()}
            payload = movement_frame(targets, duration_s)
            deadline = self.clock()+.1
            if deadline+duration_s >= self.expires:
                raise ValueError('insufficient session time for motion')
            # Record possible send before write; never retry after uncertainty.
            self.moves += 1
            self.cumulative += cost
            self._latest = None
            self.events.append({'type': 'motion_attempt', 'targets': targets,
                                'duration_s': duration_s, 'status': 'send_uncertain'})
            try:
                self._record('motion_intent_durable', {
                    'attempt_index': self.moves, 'targets': targets,
                    'deltas': deltas, 'duration_s': duration_s,
                    'start_measurements': snapshot.to_dict(),
                    'physical_arrival_verified': False})
                # Disk latency must not silently turn an old snapshot into a
                # fresh motion start. The attempt stays consumed if this fails.
                self._check()
                if (self.clock() >= deadline or
                        any(self.clock()-s.received_monotonic > .8 for s in snapshot.samples)):
                    raise TimeoutError('state/write deadline expired during journaling')
                self.transport.write(payload, deadline)
                if self.clock() > deadline:
                    raise TimeoutError('motion write over deadline')
                self._record('motion_write_returned', {'attempt_index': self.moves,
                             'physical_arrival_verified': False})
            except BaseException as exc:
                self.fault = 'motion_send_or_record_uncertain: ' + repr(exc)
                raise
            self.events[-1]['status'] = 'write_returned_not_arrival'
            self._motion_until = self.clock()+duration_s
            self._pending_targets = targets
            return {'targets': targets, 'sent_monotonic': self.clock(),
                    'duration_s': duration_s, 'physical_arrival_verified': False}
        finally:
            self.operation_lock.release()

    def confirm_arrival(self, snapshots, *, tolerance_units=2):
        """Two separately read post-motion windows; not a physical TCP claim."""
        self._acquire()
        try:
            if type(tolerance_units) is not int or not 0 <= tolerance_units <= 3:
                raise ValueError('arrival tolerance0..3')
            if len(snapshots) != 2 or snapshots[0] is snapshots[1]:
                raise ValueError('two independent snapshots required')
            if any(not any(s is accepted for accepted in self._accepted_snapshots)
                   for s in snapshots):
                raise ValueError('unknown snapshot provenance')
            self._fresh(snapshots[-1])
            if not self._pending_targets:
                raise ValueError('no pending motion')
            if (snapshots[0].started_monotonic < self._motion_until
                    or snapshots[1].started_monotonic-snapshots[0].finished_monotonic < .1):
                raise ValueError('post-motion independent windows required')
            if any(abs(s.values()[i]-v) > tolerance_units
                   for s in snapshots for i, v in self._pending_targets.items()):
                self.fault = 'arrival_error_exceeded'
                raise RuntimeError(self.fault)
            self._record('internal_arrival_confirmed', {
                'attempt_index': self.moves,
                'snapshots': [s.to_dict() for s in snapshots],
                'tolerance_units': tolerance_units, 'physical_TCP_verified': False})
            self._pending_targets = {}
            return {'internal_target_reached': True, 'physical_TCP_verified': False}
        finally:
            self.operation_lock.release()
