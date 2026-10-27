import tempfile
import unittest
from pathlib import Path
from arm_visual_servo_external.tools.audit.sdk_lifecycle_audit import audit_sdk

SDK='/ws/docs/真机/tmp/data/servo_driver_candidate_v4/candidate/ros_robot_controller/ros_robot_controller_sdk.py'

class LifecycleAuditTests(unittest.TestCase):
    def test_audit_is_static_and_finds_constructor_open_and_unreachable_close(self):
        r=audit_sdk(SDK)
        self.assertFalse(r['import_or_execution_performed'])
        self.assertTrue(r['serial_open_side_effects'])
        self.assertTrue(r['thread_lifecycle']['constructor_starts_thread'])
        self.assertTrue(r['thread_lifecycle']['infinite_loop'])
        self.assertIn('port_close_after_nonterminating_loop_unreachable',r['reasons'])
        self.assertFalse(r['safe_external_transition_ready'])
    def test_hash_and_write_paths_recorded(self):
        r=audit_sdk(SDK)
        self.assertEqual(len(r['sha256']),64)
        names={x['function'] for x in r['bus_write_paths']}
        self.assertTrue({'buf_write','bus_servo_set_position','bus_servo_set_offset','bus_servo_stop'} <= names)
    def test_missing_file_fails_closed(self):
        with self.assertRaises(FileNotFoundError):audit_sdk('/tmp/not-sdk.py')

if __name__=='__main__':unittest.main(verbosity=2)
