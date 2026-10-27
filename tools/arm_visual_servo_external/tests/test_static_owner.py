"""Real archived SDK parser/thread, fake serial, actual journals/ledger only."""
import hashlib
import importlib.util
import os
from pathlib import Path
import struct
import sys
import tempfile
import time
import types
import unittest
from unittest.mock import patch

from arm_visual_servo_external.protocol.bounded_servo_readonly import POSITION, encode_query
from arm_visual_servo_external.protocol.bus_owner import frame
from arm_visual_servo_external.runtime.journal import DurableJournal
from arm_visual_servo_external.protocol.sdk_overlay import make_overlay_class
from arm_visual_servo_external.runtime.session_ledger import SessionLedger
from arm_visual_servo_external.protocol.static_owner import StaticReadOnce, _PositionOnlyTransport
from test_sdk_thread_lifecycle import QueueSerial, SDK, EXPECTED


class PositionReplySerial(QueueSerial):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.scenario = 'normal'

    def write(self, data):
        raw = bytes(data)
        self.writes.append(raw)
        if len(raw) != 7 or raw != encode_query(raw[5], POSITION):
            raise AssertionError('non-position query reached fake serial')
        if self.scenario == 'partial_write':
            return len(raw) - 1
        if self.scenario == 'read_timeout':
            return len(raw)
        sid = raw[5]
        reply_id = 5 if self.scenario == 'wrong_id' else sid
        body = struct.pack('<BBbh', reply_id, POSITION, 0, 500 + sid)
        packet = frame(5, body)
        if self.scenario in ('bad_crc','bad_crc_then_valid'):
            bad = packet[:-1] + bytes([packet[-1] ^ 1])
            packet = bad + packet if self.scenario == 'bad_crc_then_valid' else bad
        self.incoming.put(packet)
        return len(raw)


class StaticOwnerTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.state = self.root / 'state'
        SessionLedger.provision(self.state, bus_id='FAKE')
        self.ledger = SessionLedger(self.state, bus_id='FAKE').__enter__()
        self.addCleanup(self.ledger.close)
        self.ledger.begin(session_id='session', authorization_id='fake-approval')
        self.journal = DurableJournal(self.root / 'journal', authorization_id='fake-approval',
                                      boot_id='test-boot')
        self.addCleanup(self.journal.close)
        self.assertEqual(hashlib.sha256(SDK.read_bytes()).hexdigest(), EXPECTED)
        serial = types.ModuleType('serial')
        serial.Serial = PositionReplySerial
        patcher = patch.dict(sys.modules, {'serial': serial})
        patcher.start()
        self.addCleanup(patcher.stop)
        spec = importlib.util.spec_from_file_location('static_owner_archived_sdk_test', SDK)
        sdk = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(sdk)
        self.board = make_overlay_class(sdk.Board)(device='/fake-queue-only')
        self.addCleanup(self.board.close)
        self.board.enable_reception()
        self.preflight = {'accepted': True, 'static_reads_allowed': True,
                          'mode': 'static_read_only', 'hardware_io_allowed': False,
                          'motion_enabled': False, 'auto_resume_allowed': False, 'reasons': []}
        self.callback = lambda: dict(self.preflight)

    def make_owner(self):
        return StaticReadOnce(self.board.external_transport, journal=self.journal,
                              ledger=self.ledger, session_id='session',
                              authorization_id='fake-approval', boot_id='test-boot',
                              owner_pid=os.getpid(), preflight=lambda: self.callback(),
                              synthetic=True, query_timeout_s=.1)

    def assert_single_query_hold(self, scenario):
        self.board.port.scenario = scenario
        owner = self.make_owner()
        result = owner.run()
        self.assertEqual(result['status'], 'HOLD')
        self.assertEqual(self.board.port.writes, [encode_query(6, POSITION)])
        self.assertEqual(result['query_attempt_count'], 1)
        with self.assertRaises(RuntimeError):owner.run()
        self.assertEqual(len(self.board.port.writes), 1)
        self.ledger.finish(fault=result['fault'])
        return result

    def test_complete_six_queries_wire_bytes_and_journal_order(self):
        owner = self.make_owner()
        result = owner.run()
        self.assertEqual(result['status'], 'STATIC_RECORDS_ACCEPTED_PENDING_CLOSE')
        self.assertEqual(self.board.port.writes, [encode_query(i, POSITION) for i in (6,5,4,3,2,1)])
        self.assertEqual([r['value'] for r in result['records']], [506,505,504,503,502,501])
        self.assertTrue(result['synthetic'])
        self.assertFalse(result['hardware_acceptance'])
        self.assertFalse(result['ledger_completion_allowed'])
        self.assertEqual(self.ledger.active, 'session')
        events = [r['event'] for r in DurableJournal.inspect(self.root/'journal')['records']]
        self.assertEqual(events.count('static_position_query_intent'), 6)
        self.assertEqual(events.count('static_position_query_outcome'), 6)
        for n in range(6):
            self.assertEqual(events[2+2*n:4+2*n],
                             ['static_position_query_intent','static_position_query_outcome'])
        self.board.close()
        self.assertFalse(self.board._external_thread.is_alive())
        self.assertFalse(self.board.port.is_open)
        # Supervisor, not reader, completes only after its separate close checks.
        self.ledger.finish()
        with self.assertRaises(RuntimeError):owner.run()

    def test_timeout_first_axis_no_retry(self):
        self.assert_single_query_hold('read_timeout')

    def test_wrong_id_first_axis_no_retry(self):
        result = self.assert_single_query_hold('wrong_id')
        self.assertEqual(result['records'][0]['discarded_packets'], 1)

    def test_partial_write_latched_no_retry(self):
        self.assert_single_query_hold('partial_write')
        self.assertIn('write_uncertain', self.board.external_transport.fault)

    def test_bad_crc_faults_without_retry(self):
        self.assert_single_query_hold('bad_crc')
        self.assertEqual(self.board.external_transport.fault,'crc_error')

    def test_bad_crc_then_valid_still_faults_no_remaining_axes(self):
        self.assert_single_query_hold('bad_crc_then_valid')
        self.assertEqual(self.board.external_transport.fault,'crc_error')

    def test_preflight_hold_sends_nothing(self):
        self.preflight['accepted'] = False
        self.assertEqual(self.make_owner().run()['status'], 'HOLD')
        self.assertEqual(self.board.port.writes, [])

    def test_intent_storage_failure_sends_nothing(self):
        owner = self.make_owner()
        original = self.journal.append
        def fail(event, data):
            if event == 'static_position_query_intent':raise OSError('disk full')
            return original(event, data)
        with patch.object(self.journal, 'append', side_effect=fail):
            result = owner.run()
        self.assertEqual(result['status'], 'HOLD')
        self.assertEqual(self.board.port.writes, [])
        self.assertEqual(self.ledger.active, 'session')

    def test_outcome_storage_failure_stops_remaining_axes(self):
        owner = self.make_owner()
        original = self.journal.append
        def fail(event, data):
            if event == 'static_position_query_outcome':raise OSError('disk full')
            return original(event, data)
        with patch.object(self.journal, 'append', side_effect=fail):
            self.assertEqual(owner.run()['status'], 'HOLD')
        self.assertEqual(self.board.port.writes, [encode_query(6, POSITION)])
        self.assertEqual(self.ledger.active, 'session')

    def test_revalidation_after_intent_blocks_changed_preflight(self):
        calls = 0
        def changed():
            nonlocal calls
            calls += 1
            return dict(self.preflight, accepted=calls == 1)
        self.callback = changed
        self.assertEqual(self.make_owner().run()['status'], 'HOLD')
        self.assertEqual(self.board.port.writes, [])

    def test_slow_intent_storage_expires_without_query(self):
        owner = self.make_owner()
        original = self.journal.append
        def slow(event, data):
            value = original(event, data)
            if event == 'static_position_query_intent':time.sleep(.12)
            return value
        with patch.object(self.journal, 'append', side_effect=slow):
            result = owner.run()
        self.assertEqual(result['status'], 'HOLD')
        self.assertIn('expired before send', result['fault'])
        self.assertEqual(self.board.port.writes, [])

    def test_position_transport_rejects_offset_and_out_of_order(self):
        for command, sid in ((0x22,6),(POSITION,5),(1,6)):
            transport = _PositionOnlyTransport(self.board.external_transport)
            with self.assertRaises(ValueError):
                transport.send_query(command,sid,time.monotonic()+.1)
            with self.assertRaises(RuntimeError):
                transport.send_query(POSITION,6,time.monotonic()+.1)
        self.assertEqual(self.board.port.writes, [])

    def test_single_journal_cannot_create_replacement_owner(self):
        self.make_owner()
        with self.assertRaises(RuntimeError):self.make_owner()
        self.assertEqual(self.board.port.writes, [])


if __name__ == '__main__':
    unittest.main(verbosity=2)
