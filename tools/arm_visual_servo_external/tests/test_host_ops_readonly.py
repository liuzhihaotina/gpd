"""HostOps read-only surface: observe self/temporary file, never execute."""
import os
from pathlib import Path
import tempfile
import unittest

from arm_visual_servo_external.remote.host_observation import ReadOnlyHostEvidence
from arm_visual_servo_external.remote.host_ops_readonly import ReadOnlyHostOps


class ReadOnlyHostOpsTests(unittest.TestCase):
    def test_target_observation_is_not_authorization(self):
        ops=ReadOnlyHostOps()
        row=ops.verify_target()
        self.assertFalse(row['target_verified'])
        self.assertTrue(row['boot_id'])
        self.assertFalse(ops.live_capability)

    def test_all_transition_methods_hard_denied(self):
        ops=ReadOnlyHostOps()
        for method in ('quiesce_original_and_upstream',
                       'launch_external_parked','verify_parked_instance',
                       'open_owner_once','observe_external_owner',
                       'read_position_once','close_owner_and_verify'):
            with self.subTest(method=method):
                with self.assertRaisesRegex(RuntimeError, 'privileged_host_ops_not_implemented'):
                    getattr(ops,method)()

    def test_device_path_cannot_be_overridden_for_live_ops(self):
        with self.assertRaises(ValueError):
            ReadOnlyHostOps(device_path='/tmp/fake.regular-file')

    def test_discovery_from_regular_file_remains_observation_only(self):
        with tempfile.TemporaryDirectory() as directory:
            target=Path(directory)/'fake.regular-file'
            target.write_bytes(b'FAKE ONLY\n')
            fd=os.open(target,os.O_RDONLY)
            try:
                report=ReadOnlyHostEvidence().discover_original_owner(
                    target,test_regular_file=True)
            finally:
                os.close(fd)
        self.assertEqual(report['status'],'HOLD')
        # A concurrent /proc fd race may mark scan incomplete. Never turn a
        # best-effort holder observation into required identity proof.
        if report['original'] is not None:
            self.assertEqual(report['original']['identity']['pid'],os.getpid())
        self.assertIn('no_future_serial_exclusion',report['reasons'])
        self.assertFalse(report['handover_allowed'])
        self.assertFalse(report['device_opened'])

    def test_absent_owner_does_not_become_permission(self):
        with tempfile.TemporaryDirectory() as directory:
            target=Path(directory)/'fake.regular-file'
            target.write_bytes(b'FAKE ONLY\n')
            report=ReadOnlyHostEvidence().discover_original_owner(
                target,test_regular_file=True)
        self.assertIn('exactly_one_original_fd_required',report['reasons'])
        self.assertFalse(report['read_allowed'])


if __name__=='__main__':
    unittest.main(verbosity=2)
