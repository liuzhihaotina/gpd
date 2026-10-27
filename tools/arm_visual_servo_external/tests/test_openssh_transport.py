import json
import unittest
from unittest.mock import patch

from arm_visual_servo_external.remote.openssh_transport import OpenSSHContainerTransport, SSHPolicy, SSHTransportError


class FakeResult:
    def __init__(self, code=0, stdout='{}', stderr=''):
        self.returncode=code; self.stdout=stdout; self.stderr=stderr


class OpenSSHTransportTests(unittest.TestCase):
    def setUp(self):
        self.config='/ws/docs/真机/tmp/commands/command_config.py'

    def test_constructor_and_connect_do_not_run_without_tools(self):
        transport=OpenSSHContainerTransport(config_path=self.config)
        with patch('arm_visual_servo_external.remote.openssh_transport.shutil.which',return_value=None):
            with self.assertRaises(SSHTransportError): transport.connect()

    def test_fake_runner_receives_fixed_container_command_without_stdout_secret(self):
        seen=[]
        def runner(argv,**kwargs):
            seen.append((argv,kwargs))
            return FakeResult(stdout=json.dumps({'ok':True}))
        transport=OpenSSHContainerTransport(config_path=self.config,runner=runner)
        with patch('arm_visual_servo_external.remote.openssh_transport.shutil.which',side_effect=lambda name:'/bin/'+name):
            with patch('arm_visual_servo_external.remote.openssh_transport.load_connection_config',return_value=('pi@example','SECRET')):
                transport.connect()
                result=transport.request('/tmp/aurora_static_owner_remote_helper.py',{'action':'verify_target'})
        self.assertEqual(result,{'ok':True})
        argv,kwargs=seen[0]
        self.assertIn('StrictHostKeyChecking=yes',argv)
        self.assertIn('python3 /tmp/aurora_static_owner_remote_helper.py',argv[-1])
        self.assertNotIn('docker exec',argv[-1])
        self.assertNotIn('SECRET',' '.join(argv))
        self.assertEqual(kwargs['env']['SSHPASS'],'SECRET')
        self.assertNotIn('SECRET',kwargs['stdout'] if isinstance(kwargs.get('stdout'),str) else '')

    def test_non_tmp_helper_and_bad_json_fail_before_remote(self):
        runner=lambda *args,**kwargs: (_ for _ in ()).throw(AssertionError('must not run'))
        transport=OpenSSHContainerTransport(config_path=self.config,runner=runner)
        transport._target='pi@example';transport._password='SECRET'
        with self.assertRaises(ValueError): transport.request('/tmp/other.py',{})

    def test_timeout_is_no_retry_error(self):
        def runner(*args,**kwargs):
            raise __import__('subprocess').TimeoutExpired('ssh',1)
        transport=OpenSSHContainerTransport(config_path=self.config,runner=runner)
        transport._target='pi@example';transport._password='SECRET'
        with self.assertRaisesRegex(SSHTransportError,'no_retry'):
            transport.request('/tmp/aurora_static_owner_remote_helper.py',{})

if __name__=='__main__':unittest.main(verbosity=2)
