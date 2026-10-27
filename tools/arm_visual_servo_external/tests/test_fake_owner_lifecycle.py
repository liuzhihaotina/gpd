import tempfile
from pathlib import Path
import unittest
from unittest.mock import patch
from arm_visual_servo_external.tools.fake.fake_owner_lifecycle import run_rehearsal
from arm_visual_servo_external.runtime.handover_preflight import evaluate
from arm_visual_servo_external.runtime.session_ledger import SessionLedger
from arm_visual_servo_external.runtime.journal import DurableJournal


class FakeOwnerLifecycleTests(unittest.TestCase):
    def run_case(self, scenario):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / 'one-shot'
            result = run_rehearsal(root, scenario=scenario)
            self.assertTrue(result['synthetic'])
            self.assertFalse(result['hardware_io'])
            self.assertFalse(result['hardware_acceptance'])
            self.assertFalse(result['motion_sent'])
            self.assertFalse(result['restart_allowed'])
            self.assertFalse(result['old_driver_auto_resume'])
            self.assertTrue(result['worker_exited'])
            self.assertTrue(result['journal_integrity_valid'])
            self.assertTrue(result['parked_before_fake_open'])
            with self.assertRaises(FileExistsError):
                run_rehearsal(root, scenario=scenario)
            return result

    def test_complete_subprocess_lifecycle(self):
        result = self.run_case('normal')
        self.assertEqual(result['status'], 'FAKE_REHEARSAL_PASSED')
        self.assertEqual(result['queries'], [6, 5, 4, 3, 2, 1])
        self.assertEqual(result['records_received'], 6)
        self.assertTrue(result['fake_fd_closed_verified'])
        self.assertTrue(result['structural_audit']['accepted'])
        self.assertTrue(result['handover_preflight']['accepted'])
        self.assertFalse(result['handover_preflight']['hardware_io_allowed'])
        events = result['journal_events']
        self.assertLess(events.index('parked_identity_verified'), events.index('handover_preflight'))
        self.assertLess(events.index('handover_preflight'), events.index('fake_open_permit'))
        self.assertLess(events.index('fake_open_permit'), events.index('fake_child_fd_verified'))
        self.assertLess(events.index('fake_fd_release_verified'), events.index('rehearsal_completed'))

    def test_timeout_stops_at_first_id_without_retry(self):
        result = self.run_case('read_timeout')
        self.assertEqual(result['status'], 'HOLD')
        self.assertEqual(result['queries'], [6])
        self.assertEqual(result['records_received'], 1)
        self.assertFalse(result['structural_audit']['accepted'])
        self.assertTrue(result['fake_fd_closed_verified'])
        self.assertIn('latched_fault', result['journal_events'])

    def test_wrong_id_stops_at_first_query(self):
        result = self.run_case('wrong_id')
        self.assertEqual(result['status'], 'HOLD')
        self.assertEqual(result['queries'], [6])
        self.assertFalse(result['structural_audit']['accepted'])
        self.assertTrue(result['fake_fd_closed_verified'])

    def test_preflight_rejection_prevents_open_and_all_queries(self):
        # Test-injected faults only. Each calls the actual evaluator with one
        # modified observation; no production flag to bypass/rewrite evidence.
        for gap in ('fd_scan_gap','ledger_session_changed','live_enabled','missing_owner'):
            with self.subTest(gap=gap), tempfile.TemporaryDirectory() as tmp:
                root=Path(tmp)
                bus_state=root/'state'
                SessionLedger.provision(bus_state,bus_id='FAKE-REGULAR-FILE-BUS')
                captured=[]
                def evaluate_gap(**kwargs):
                    if gap=='fd_scan_gap':
                        kwargs['fd_audit']=dict(kwargs['fd_audit'],scan_complete=False)
                    elif gap=='ledger_session_changed':
                        kwargs['ledger_status']=dict(kwargs['ledger_status'],active='another-session')
                    elif gap=='live_enabled':
                        kwargs['live_action_enabled']=True
                    else:
                        kwargs['external_owner']=None
                    result=evaluate(**kwargs)
                    captured.append(result)
                    return result
                with patch('arm_visual_servo_external.tools.fake.fake_owner_lifecycle.evaluate_handover_preflight',side_effect=evaluate_gap):
                    result=run_rehearsal(root/'session',bus_state=bus_state,authorization_id='once')
                self.assertEqual(result['status'],'HOLD')
                self.assertEqual(len(captured),1)
                self.assertFalse(captured[0]['accepted'])
                self.assertEqual(result['records_received'],0)
                self.assertTrue(result['worker_exited'])
                self.assertNotIn('fake_open_permit',result['journal_events'])
                self.assertNotIn('fake_child_fd_verified',result['journal_events'])
                self.assertTrue(result['persistent_bus_fault'])
                with self.assertRaises(RuntimeError):
                    run_rehearsal(root/'new-session',bus_state=bus_state,authorization_id='new')

    def test_preflight_record_storage_failure_prevents_open(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            original=DurableJournal.append
            def fail_preflight(journal,event,data):
                if event=='handover_preflight':raise OSError('preflight fsync unavailable')
                return original(journal,event,data)
            with patch.object(DurableJournal,'append',fail_preflight):
                result=run_rehearsal(root/'session')
            self.assertEqual(result['status'],'HOLD')
            self.assertEqual(result['records_received'],0)
            self.assertNotIn('fake_open_permit',result['journal_events'])
            self.assertTrue(result['worker_exited'])
            self.assertTrue(result['persistent_bus_fault'])

    def test_watchdog_reaps_only_own_hung_worker(self):
        result = self.run_case('worker_hang')
        self.assertEqual(result['status'], 'HOLD')
        self.assertIn('TimeoutError', result['fault'])
        self.assertEqual(result['records_received'], 0)
        self.assertFalse(result['fake_fd_closed_verified'])
        self.assertTrue(result['worker_exited'])
        self.assertIn('latched_fault', result['journal_events'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
