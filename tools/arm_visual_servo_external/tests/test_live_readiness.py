import unittest
from arm_visual_servo_external.authorization.authorization_gate import StaticAuthorizationPacket
from arm_visual_servo_external.remote.live_readiness import audit_local_readiness

class ReadinessTests(unittest.TestCase):
    def packet(self):
        return StaticAuthorizationPacket('AUTH','SESSION','remote boot','config.py:env',
            '/ws/docs/真机/tmp/commands/command_config.py','ROBOT_SSH_TARGET')
    def test_local_audit_blocks_until_real_adapter_exists(self):
        result=audit_local_readiness(self.packet())
        self.assertEqual(result['status'],'BLOCKED')
        self.assertIn('production_remote_adapter_not_implemented',result['reasons'])
        self.assertFalse(result['execution_allowed'])
        self.assertFalse(result['credentials_loaded'])
        self.assertFalse(result['remote_contacted'])
    def test_audit_rejects_untrusted_adapter_name(self):
        result=audit_local_readiness(self.packet(),real_adapter_path='/tmp/launcher.py')
        self.assertIn('real_adapter_filename_invalid',result['reasons'])
        self.assertIn('real_adapter_missing',result['reasons'])

if __name__=='__main__':unittest.main(verbosity=2)
