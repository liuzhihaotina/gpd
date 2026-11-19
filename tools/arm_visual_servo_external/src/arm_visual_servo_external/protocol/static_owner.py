"""One-shot, position-only static read core. No device opening or live CLI.

Caller supplies an already exclusively owned transport, durable journal,
consumed active ledger and fresh supervised preflight callback. This core does
not prove their physical truth. The supervisor owns port cleanup and must only
complete the shared ledger after receiver exit and fd-release verification.
"""
import math
import threading
import time

from arm_visual_servo_external.protocol.bounded_servo_readonly import BoundedServoReader, POSITION, encode_query
from arm_visual_servo_external.protocol.static_read_acceptance import READ_ORDER, audit_static_reads


class _PositionOnlyTransport:
    """Only these six ordered position-query byte strings can reach write()."""
    def __init__(self, transport):
        self.transport = transport
        self.next_index = 0
        self.fault = None

    def send_query(self, command, servo_id, deadline):
        if self.fault is not None:
            raise RuntimeError('position-only transport faulted')
        if (type(command) is not int or command != POSITION or type(servo_id) is not int
                or self.next_index >= len(READ_ORDER)
                or servo_id != READ_ORDER[self.next_index]):
            self.fault = 'unexpected_query'
            raise ValueError('only ID6..1 position queries, each once')
        # Consume before write: even an exception may mean partial transmission.
        self.next_index += 1
        try:
            self.transport.write(encode_query(servo_id, POSITION), deadline)
        except BaseException:
            self.fault = 'query_write_uncertain'
            raise

    def receive(self, timeout):
        return self.transport.receive(timeout)


class StaticReadOnce:
    """Append intent before every query; any failure forbids remaining axes.

    There is deliberately no step(), arm(), offset(), stop(), or reset().
    Callback/transport timing still requires an external process watchdog.
    synthetic=True must be used for every fake transport; structural acceptance
    of fake records never becomes real hardware acceptance.
    """
    def __init__(self, transport, *, journal, ledger, session_id, authorization_id,
                 boot_id, owner_pid, preflight, synthetic, clock=time.monotonic,
                 query_timeout_s=.3):
        if type(synthetic) is not bool or not callable(preflight):
            raise ValueError('explicit provenance and supervised preflight required')
        if any(not isinstance(s, str) or not s.strip()
               for s in (session_id, authorization_id, boot_id)):
            raise ValueError('explicit session, authorization and boot identity required')
        if type(owner_pid) is not int or owner_pid <= 0:
            raise ValueError('positive owner PID required')
        if (type(query_timeout_s) not in (int, float) or not math.isfinite(query_timeout_s)
                or not .01 <= query_timeout_s <= .3):
            raise ValueError('query timeout must be .01.. .3 seconds')
        self._clock, self._preflight = clock, preflight
        self._journal, self._ledger = journal, ledger
        self._session, self._authorization = session_id, authorization_id
        self._boot, self._pid, self._synthetic = boot_id, owner_pid, synthetic
        self._timeout = query_timeout_s
        self._transport = _PositionOnlyTransport(transport)
        # max_discard=1: wrong/stale/queued packets stop this static trial rather
        # than waiting for a nicer packet and masking the fault.
        self._reader = BoundedServoReader(self._transport.send_query,
                                         self._transport.receive, threading.Lock(),
                                         clock=clock, max_discard=1)
        self._run_lock = threading.Lock()
        self._used = False
        self.fault = None
        self.records = []
        self._journal.claim_owner()  # Same journal cannot create a second reader.

    def _validate(self):
        self._ledger.active_evidence(session_id=self._session,
                                     authorization_id=self._authorization)
        evidence = self._preflight()
        if (not isinstance(evidence, dict) or evidence.get('accepted') is not True
                or evidence.get('static_reads_allowed') is not True
                or evidence.get('mode') != 'static_read_only'
                or evidence.get('hardware_io_allowed') is not False
                or evidence.get('motion_enabled') is not False
                or evidence.get('auto_resume_allowed') is not False
                or evidence.get('reasons') not in ([], ())):
            raise RuntimeError('static_preflight_incomplete_or_hold')
        # The callback must not silently change the consumed session.
        self._ledger.active_evidence(session_id=self._session,
                                     authorization_id=self._authorization)

    def run(self):
        if not self._run_lock.acquire(blocking=False):
            raise RuntimeError('static trial already running')
        try:
            if self._used:
                raise RuntimeError('static trial consumed; no retry')
            self._used = True
            try:
                for sequence, sid in enumerate(READ_ORDER, 1):
                    self._validate()
                    intent_time = self._clock()
                    self._journal.append('static_position_query_intent', {
                        'sequence': sequence, 'servo_id': sid, 'command': POSITION,
                        'session_id': self._session, 'synthetic': self._synthetic,
                        'motion_write': False, 'offset_write': False})
                    # Slow storage or failed revalidation cannot release old intent.
                    self._validate()
                    remaining = self._timeout - (self._clock() - intent_time)
                    if remaining < .001:
                        raise TimeoutError('query intent expired before send')
                    result = self._reader.read(sid, POSITION, timeout_s=remaining)
                    row = result.to_dict()
                    row.update(sequence=sequence, command='position', wire_command=POSITION,
                               session_id=self._session, boot_id=self._boot, owner_pid=self._pid,
                               source=('matching_hardware_reply'
                                       if result.status == 'matching_reply_received'
                                       and result.wire_id_command_matched
                                       else 'unavailable_no_cache_fallback'),
                               synthetic=self._synthetic,
                               hardware_io=not self._synthetic,
                               offset_write=False, motion_write=False)
                    self.records.append(row)
                    self._journal.append('static_position_query_outcome', row)
                    if (result.status != 'matching_reply_received'
                            or result.discarded_packets != 0
                            or not result.wire_id_command_matched
                            or result.target_cache_used):
                        raise RuntimeError('static_read_failed_ID' + str(sid))
                self._validate()
                audit = audit_static_reads(self.records, boot_id=self._boot,
                                           owner_pid=self._pid, session_id=self._session)
                if not audit['accepted']:
                    raise RuntimeError('static_records_rejected')
                self._journal.append('static_read_structure_accepted', {
                    'synthetic': self._synthetic, 'hardware_acceptance': False,
                    'port_release_verified': False})
            except BaseException as exc:
                self.fault = type(exc).__name__ + ': ' + str(exc)
                self._transport.fault = self._transport.fault or self.fault
                try:
                    self._journal.append('static_read_fault', {'reason': self.fault,
                                          'no_retry': True, 'synthetic': self._synthetic})
                except BaseException:
                    pass  # Ledger remains active; caller must not finish success.
                if not isinstance(exc, Exception):
                    raise
            return {'schema': 'external-static-owner-core-v1',
                    'status': 'HOLD' if self.fault else 'STATIC_RECORDS_ACCEPTED_PENDING_CLOSE',
                    'fault': self.fault, 'records': list(self.records),
                    'query_attempt_count': self._transport.next_index,
                    'synthetic': self._synthetic, 'hardware_acceptance': False,
                    'motion_sent': False, 'port_release_verified': False,
                    'ledger_completion_allowed': False, 'restart_allowed': False}
        finally:
            self._run_lock.release()
