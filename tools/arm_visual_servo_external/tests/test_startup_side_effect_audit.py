"""Fake-serial startup byte trace and AST callback inventory regression."""
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from arm_visual_servo_external.protocol.bounded_servo_readonly import POSITION, encode_query
from arm_visual_servo_external.tools.audit.startup_side_effect_audit import run_audit, node_board_inventory, classify_frame


class StartupSideEffectAuditTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.result = run_audit()

    def test_sdk_constructor_has_no_wire_writes_but_does_open(self):
        bare = self.result['bare_sdk']
        self.assertEqual(bare['startup_writes'], [])
        events = bare['serial_trace']
        names = [r['event'] for r in events]
        self.assertLess(names.index('set_rts'), names.index('open_fake_port'))
        self.assertLess(names.index('set_dtr'), names.index('open_fake_port'))
        self.assertFalse(events[names.index('set_rts')]['value'])
        self.assertFalse(events[names.index('set_dtr')]['value'])
        self.assertFalse(self.result['physical_RTS_DTR_verified'])

    def test_ros_node_initialization_is_not_sdk_constructor(self):
        replay = self.result['ros_startup_replay']
        self.assertEqual([r['class'] for r in replay['startup_writes']],
                         ['PWM_ID1_OFFSET_ZERO_WRITE_NOT_ARM_BUS_ID1',
                          'FOUR_MOTOR_SPEED_ZERO_WRITE'])
        self.assertEqual([r['function'] for r in replay['startup_writes']], [4,3])
        self.assertFalse(self.result['real_ros_started'])
        self.assertFalse(self.result['node_inventory']['ros_node_imported'])

    def test_overlay_queries_only_close_without_additional_bytes(self):
        external = self.result['external_overlay']
        self.assertEqual(external['startup_writes'], [])
        self.assertEqual([r['hex'] for r in external['six_position_queries']],
                         [encode_query(i,POSITION).hex() for i in (6,5,4,3,2,1)])
        self.assertEqual(external['shutdown_additional_writes'],0)
        self.assertEqual(len(external['blocked_legacy_paths']),8)
        self.assertTrue(external['write_after_close_blocked'])
        self.assertTrue(external['receiver_thread_exited'])
        self.assertTrue(external['fake_port_closed'])

    def test_callback_inventory_includes_arm_motor_and_pwm_commands(self):
        callbacks = self.result['node_inventory']['callback_board_calls']
        self.assertIn('bus_servo_set_position',
                      [r['method'] for r in callbacks['set_bus_servo_position']])
        self.assertIn('bus_servo_enable_torque',
                      [r['method'] for r in callbacks['set_bus_servo_state']])
        self.assertIn('set_motor_duty',
                      [r['method'] for r in callbacks['set_motor_speeds_callback']])
        self.assertIn('pwm_servo_set_position',
                      [r['method'] for r in callbacks['set_pwm_servo_state']])

    def test_source_hash_mismatch_prevents_import(self):
        with tempfile.TemporaryDirectory() as tmp:
            altered = Path(tmp)/'sdk.py'
            altered.write_text('raise AssertionError("must not execute")')
            with patch('arm_visual_servo_external.tools.audit.startup_side_effect_audit.importlib.util.spec_from_file_location') as importer:
                with self.assertRaises(ValueError):run_audit(sdk_path=altered)
                importer.assert_not_called()
            with self.assertRaises(ValueError):node_board_inventory(altered)

    def test_invalid_envelopes_crc_and_unallowed_command_classified(self):
        from arm_visual_servo_external.protocol.bus_owner import frame
        self.assertEqual(classify_frame(frame(5,b'\x20\x06\x00'))['class'],
                         'FORBIDDEN_IN_STATIC_OWNER')
        for raw in (b'',b'junk',encode_query(6,POSITION)[:-1]+b'\x00'):
            with self.assertRaises(ValueError):classify_frame(raw)


if __name__ == '__main__':
    unittest.main(verbosity=2)
