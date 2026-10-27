"""Read-only host observation tests; only private regular files and self /proc."""
import os
from pathlib import Path
import tempfile
import unittest

from arm_visual_servo_external.remote.host_observation import ReadOnlyHostEvidence


class ReadOnlyHostEvidenceTests(unittest.TestCase):
    def test_self_process_identity_not_module_attestation(self):
        evidence = ReadOnlyHostEvidence().observe_process(os.getpid())
        self.assertEqual(evidence['identity']['pid'], os.getpid())
        self.assertEqual(len(evidence['identity']['exe_sha256']), 64)
        self.assertIsNone(evidence['module_sha256'])
        self.assertFalse(evidence['loaded_module_attested'])
        self.assertFalse(evidence['usable_as_authenticated_owner'])

    def test_regular_file_holder_observed_without_open_permit(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory)/'fake.regular-file'
            target.write_bytes(b'FAKE ONLY\n')
            fd = os.open(target, os.O_RDONLY)
            try:
                evidence = ReadOnlyHostEvidence().observe_device(
                    target, test_regular_file=True)
            finally:
                os.close(fd)
        self.assertTrue(any(owner['pid'] == os.getpid() for owner in evidence['fd_audit']['owners']))
        self.assertFalse(evidence['host_wide_exclusivity_proven'])
        self.assertFalse(evidence['future_exclusivity_proven'])
        self.assertFalse(evidence['live_open_allowed'])
        self.assertIn('synthetic_regular_file_not_character_device', evidence['reasons'])

    def test_preflight_report_binds_self_to_fake_fd_and_still_holds(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory)/'fake.regular-file'
            target.write_bytes(b'FAKE ONLY\n')
            fd = os.open(target, os.O_RDONLY)
            try:
                result = ReadOnlyHostEvidence().preflight_report(
                    os.getpid(), path=target, test_regular_file=True)
            finally:
                os.close(fd)
        self.assertEqual(result['status'], 'HOLD')
        self.assertEqual(result['original_pid'], os.getpid())
        self.assertNotIn('original_serial_owner_not_uniquely_bound', result['reasons'])
        self.assertIn('loaded_module_identity_unproven', result['reasons'])
        self.assertIn('host_proc_scope_not_independently_attested', result['reasons'])
        self.assertFalse(result['execution_allowed'])
        self.assertFalse(result['signals_sent'])
        self.assertFalse(result['serial_opened'])

    def test_preflight_report_rejects_missing_original_owner(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory)/'fake.regular-file'
            target.write_bytes(b'FAKE ONLY\n')
            result = ReadOnlyHostEvidence().preflight_report(
                os.getpid(), path=target, test_regular_file=True)
        self.assertIn('original_serial_owner_not_uniquely_bound', result['reasons'])
        self.assertEqual(result['device']['fd_audit']['owners'], [])

    def test_preflight_invalid_upstream_pid_list_rejected(self):
        observer=ReadOnlyHostEvidence()
        for pids in ((os.getpid(),), (0,), (1,1), ('1',)):
            with self.assertRaises(ValueError):
                observer.preflight_report(os.getpid(), upstream_pids=pids,
                                          path='/tmp/fake',test_regular_file=True)

    def test_wrong_target_and_real_device_test_mode_rejected_without_scan(self):
        evidence = ReadOnlyHostEvidence()
        with self.assertRaises(ValueError):
            evidence.observe_device('/tmp/not-rrc')
        with self.assertRaises(ValueError):
            evidence.observe_device('/dev/rrc', test_regular_file=True)

    def test_scan_gap_cannot_appear_complete(self):
        fake_audit = lambda path, *, expected_kind: {
            'path': str(path), 'scan_complete': False, 'owners': [],
            'reasons': ['injected_permission_gap'],
            'scope': 'processes_visible_in_current_proc_mount_only',
            'serial_exclusivity_proven': False, 'observation_is_atomic': False,
        }
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory)/'fake.regular-file'
            target.write_bytes(b'FAKE ONLY\n')
            result = ReadOnlyHostEvidence(audit=fake_audit).observe_device(
                target, test_regular_file=True)
        self.assertIn('fd_scan_incomplete', result['reasons'])
        self.assertFalse(result['observation_complete_in_visible_proc'])
        self.assertFalse(result['live_open_allowed'])

    def test_false_scope_overclaim_is_rejected(self):
        fake_audit = lambda path, *, expected_kind: {
            'path': str(path), 'scan_complete': True, 'owners': [], 'reasons': [],
            'scope': 'all-host-namespaces', 'serial_exclusivity_proven': True,
            'observation_is_atomic': True,
        }
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory)/'fake.regular-file'
            target.write_bytes(b'FAKE ONLY\n')
            result = ReadOnlyHostEvidence(audit=fake_audit).observe_device(
                target, test_regular_file=True)
        self.assertIn('fd_scope_missing_or_overclaimed', result['reasons'])
        self.assertIn('fd_audit_overclaim', result['reasons'])
        self.assertFalse(result['live_open_allowed'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
