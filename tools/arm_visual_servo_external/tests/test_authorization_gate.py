import unittest
from arm_visual_servo_external.authorization.authorization_gate import StaticAuthorizationPacket, validate_packet

class AuthorizationGateTests(unittest.TestCase):
    def packet(self, **changes):
        values=dict(authorization_id='AUTH-STATIC-001',session_id='SESSION-STATIC-001',
                    boot_id_source='remote:/proc/sys/kernel/random/boot_id',
                    target_source='command_config.py:ROBOT_SSH_TARGET',
                    config_path='/ws/docs/真机/tmp/commands/command_config.py',
                    target_env_name='ROBOT_SSH_TARGET')
        values.update(changes)
        return StaticAuthorizationPacket(**values)

    def test_complete_packet_is_ready_only_for_explicit_auth(self):
        result=validate_packet(self.packet())
        self.assertEqual(result['status'],'READY_FOR_EXPLICIT_AUTHORIZATION')
        self.assertTrue(result['ready_for_explicit_authorization'])
        self.assertFalse(result['execution_allowed'])
        self.assertFalse(result['hardware_io_allowed'])
        self.assertFalse(result['motion_authorized'])

    def test_pending_ids_are_not_valid_authorization(self):
        packet=self.packet(authorization_id='PENDING_OPERATOR_ISSUE',session_id='PENDING_NEW_SESSION')
        result=validate_packet(packet)
        self.assertEqual(result['status'],'HOLD')
        self.assertIn('authorization_id_missing',result['reasons'])
        self.assertIn('session_id_missing',result['reasons'])

    def test_packet_rejects_any_motion_or_recovery_permission(self):
        for field in ('offset_reads','motion_writes','gripper_writes','stop_writes',
                      'publish_joint_states','auto_resume','auto_reverse','descent',
                      'close_gripper'):
            result=validate_packet(self.packet(**{field:True}))
            self.assertEqual(result['status'],'HOLD',field)

    def test_packet_rejects_wrong_target_source_or_budget(self):
        for changes in ({'config_path':'/tmp/config.py'},
                        {'target_env_name':'ROBOT_IP'},
                        {'position_ids':(1,2,3,4,5,6)},
                        {'max_queries':7}, {'retries':1},
                        {'real_execution':True}):
            self.assertEqual(validate_packet(self.packet(**changes))['status'],'HOLD')

if __name__=='__main__':unittest.main(verbosity=2)
