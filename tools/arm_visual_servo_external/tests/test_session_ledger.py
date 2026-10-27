"""Temporary regular-file ledger tests; no device or robot operations."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

from arm_visual_servo_external.runtime.session_ledger import SessionLedger
from arm_visual_servo_external.tools.fake.fake_owner_lifecycle import run_rehearsal


class SessionLedgerTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.state = self.root / 'bus-state'
        SessionLedger.provision(self.state, bus_id='FAKE-REGULAR-FILE-BUS')

    def ledger(self):
        return SessionLedger(self.state, bus_id='FAKE-REGULAR-FILE-BUS')

    def test_complete_then_distinct_authorization_can_begin(self):
        with self.ledger() as ledger:
            ledger.begin(session_id='one', authorization_id='auth1')
            ledger.finish()
        with self.ledger() as ledger:
            ledger.begin(session_id='two', authorization_id='auth2')
            ledger.finish()
            self.assertEqual(ledger.used_authorizations, {'auth1', 'auth2'})

    def test_reused_authorization_rejected_after_reopen(self):
        with self.ledger() as ledger:
            ledger.begin(session_id='one', authorization_id='auth1')
            ledger.finish()
        with self.ledger() as ledger:
            with self.assertRaises(RuntimeError):
                ledger.begin(session_id='new-directory', authorization_id='auth1')

    def test_fault_survives_process_restart_and_new_directory(self):
        result = run_rehearsal(self.root / 'failed', scenario='read_timeout',
                               bus_state=self.state, authorization_id='first')
        self.assertEqual(result['status'], 'HOLD')
        code = ('from arm_visual_servo_external.runtime.session_ledger import SessionLedger;import sys\n'
                'with SessionLedger(sys.argv[1],bus_id="FAKE-REGULAR-FILE-BUS") as l:\n'
                ' try:l.begin(session_id="new-output-directory",authorization_id="new-auth")\n'
                ' except RuntimeError:sys.exit(42)\n')
        child = subprocess.run([sys.executable, '-c', code, str(self.state)],
                               capture_output=True, timeout=5)
        self.assertEqual(child.returncode, 42, child.stderr)
        with self.assertRaises(RuntimeError):
            run_rehearsal(self.root / 'new-output', bus_state=self.state, authorization_id='third')
        self.assertFalse((self.root / 'new-output' / 'fake-bus.regular-file').exists())

    def test_interrupted_active_session_remains_hold(self):
        code = ('from arm_visual_servo_external.runtime.session_ledger import SessionLedger;import sys,os\n'
                'with SessionLedger(sys.argv[1],bus_id="FAKE-REGULAR-FILE-BUS") as l:\n'
                ' l.begin(session_id="crashed",authorization_id="consumed")\n'
                ' os._exit(17)\n')
        child = subprocess.run([sys.executable, '-c', code, str(self.state)], timeout=5)
        self.assertEqual(child.returncode, 17)
        with self.ledger() as ledger:
            self.assertEqual(ledger.active, 'crashed')
            with self.assertRaises(RuntimeError):
                ledger.begin(session_id='new', authorization_id='new')

    def test_deleted_truncated_and_changed_bus_rejected(self):
        with self.assertRaises(ValueError):
            with SessionLedger(self.state, bus_id='other-bus'):
                pass
        path = self.state / 'bus-events.jsonl'
        path.write_bytes(path.read_bytes()[:-1])
        with self.assertRaises(ValueError):
            with self.ledger():pass
        path.unlink()
        with self.assertRaises(FileNotFoundError):
            with self.ledger():pass
        self.assertFalse(path.exists())

    def test_partial_append_latches_and_does_not_retry(self):
        with self.ledger() as ledger:
            original = os.write
            def partial(fd, data):
                return original(fd, data[:10])
            with patch('arm_visual_servo_external.runtime.session_ledger.os.write', side_effect=partial) as writer:
                with self.assertRaises(OSError):
                    ledger.begin(session_id='one', authorization_id='auth')
                self.assertEqual(writer.call_count, 1)
            with self.assertRaises(RuntimeError):
                ledger.begin(session_id='two', authorization_id='new')
        with self.assertRaises((ValueError, KeyError)):
            with self.ledger():pass

    def test_other_process_cannot_enter_held_bus_ledger(self):
        code = ('from arm_visual_servo_external.runtime.session_ledger import SessionLedger;import sys\n'
                'try:\n'
                ' with SessionLedger(sys.argv[1],bus_id="FAKE-REGULAR-FILE-BUS"):pass\n'
                'except BlockingIOError:sys.exit(42)\n')
        with self.ledger():
            child = subprocess.run([sys.executable, '-c', code, str(self.state)],
                                   capture_output=True, timeout=5)
            self.assertEqual(child.returncode, 42, child.stderr)

    def test_begin_fsync_failure_prevents_child_launch(self):
        with patch('arm_visual_servo_external.runtime.session_ledger.os.fsync', side_effect=OSError('injected disk failure')):
            with self.assertRaises(OSError):
                run_rehearsal(self.root / 'disk-failed', bus_state=self.state, authorization_id='once')
        self.assertFalse((self.root / 'disk-failed' / 'fake-bus.regular-file').exists())
        # The uncertain write may be present: if readable, it remains active,
        # never a new authorization opportunity.
        with self.ledger() as ledger:
            with self.assertRaises(RuntimeError):
                ledger.begin(session_id='retry', authorization_id='new')

    def test_fault_finish_storage_failure_leaves_active_hold(self):
        with self.ledger() as ledger:
            ledger.begin(session_id='one', authorization_id='one')
            with patch('arm_visual_servo_external.runtime.session_ledger.os.write', side_effect=OSError('disk full')):
                with self.assertRaises(OSError):
                    ledger.finish(fault='read failed')
        with self.ledger() as ledger:
            self.assertEqual(ledger.active, 'one')
            with self.assertRaises(RuntimeError):
                ledger.begin(session_id='two', authorization_id='two')

    def test_active_evidence_requires_exact_current_session(self):
        with self.ledger() as ledger:
            ledger.begin(session_id='one',authorization_id='approval')
            evidence=ledger.active_evidence(session_id='one',authorization_id='approval')
            self.assertEqual(evidence['active'],'one')
            with self.assertRaises(RuntimeError):
                ledger.active_evidence(session_id='other',authorization_id='approval')
            with self.assertRaises(RuntimeError):
                ledger.active_evidence(session_id='one',authorization_id='other')
            ledger.finish()
            with self.assertRaises(RuntimeError):
                ledger.active_evidence(session_id='one',authorization_id='approval')

    def test_same_bus_rehearsal_consumes_authorization_before_spawn(self):
        result = run_rehearsal(self.root / 'one', bus_state=self.state, authorization_id='once')
        self.assertEqual(result['ledger_scope'], 'shared_fake_bus')
        self.assertTrue(result['authorization_consumed'])
        with self.assertRaises(RuntimeError):
            run_rehearsal(self.root / 'two', bus_state=self.state, authorization_id='once')
        self.assertFalse((self.root / 'two' / 'fake-bus.regular-file').exists())


if __name__ == '__main__':
    unittest.main(verbosity=2)
