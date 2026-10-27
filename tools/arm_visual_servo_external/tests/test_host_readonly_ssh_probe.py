"""Read-only host SSH probe uses fake runner; no network/device access."""
import json
import unittest
from unittest.mock import patch

from arm_visual_servo_external.remote.host_readonly_ssh_probe import (
    HOST_READ_ONLY, probe_host,
)


class FakeResult:
    def __init__(self, code=0, stdout='{}'):
        self.returncode=code
        self.stdout=stdout


class HostReadonlySSHProbeTests(unittest.TestCase):
    def test_probe_command_only_scans_proc_and_stats_target(self):
        seen=[]
        def runner(argv, **kwargs):
            seen.append((argv,kwargs))
            return FakeResult(stdout=json.dumps({
                'schema':'aurora-host-rrc-observation-v1','status':'HOLD',
                'execution_allowed':False,'scan_complete':False,'owners':[],
                'scan_scope':'host_visible_proc_only','gap_count':1,
                'signals_sent':False,'device_opened':False,
                'hardware_queries':0,'motion_sent':False,
                'module_identity_attested':False,'serial_exclusivity_proven':False,
                'observation_is_atomic':False,'future_exclusivity_proven':False,
                'reason':'synthetic_test_response'}))
        with patch('arm_visual_servo_external.remote.host_readonly_ssh_probe.load_connection_config',
                   return_value=('fake@invalid','FAKE-ONLY')):
            row=probe_host(runner=runner,which=lambda name:'/fake/'+name)
        self.assertEqual(row['status'],'HOLD')
        self.assertEqual(len(seen),1)
        argv,kwargs=seen[0]
        self.assertEqual(argv[-1],'python3 -')
        self.assertIn('StrictHostKeyChecking=yes',argv)
        self.assertNotIn('FAKE-ONLY',' '.join(argv))
        self.assertEqual(kwargs['env']['SSHPASS'],'FAKE-ONLY')
        self.assertIn("os.stat('/dev/rrc')",kwargs['input'])
        self.assertNotIn("open('/dev/rrc'",kwargs['input'])
        self.assertNotIn('os.kill(',kwargs['input'])
        self.assertFalse(row['execution_allowed'])

    def test_sudo_read_only_uses_fixed_noninteractive_interpreter(self):
        seen=[]
        def runner(argv, **kwargs):
            seen.append((argv,kwargs))
            return FakeResult(code=1)
        with patch('arm_visual_servo_external.remote.host_readonly_ssh_probe.load_connection_config',
                   return_value=('fake@invalid','FAKE-ONLY')):
            row=probe_host(runner=runner,which=lambda name:'/fake/'+name,
                           sudo_read_only=True)
        self.assertEqual(row['status'],'HOLD')
        self.assertEqual(len(seen),1)
        self.assertEqual(seen[0][0][-1],'sudo -n python3 -')
        self.assertEqual(seen[0][1]['input'],HOST_READ_ONLY)
        self.assertFalse(row['execution_allowed'])

    def test_ssh_failure_returns_hold_without_retry(self):
        seen=[]
        def runner(argv,**kwargs):
            seen.append(argv)
            return FakeResult(code=255)
        with patch('arm_visual_servo_external.remote.host_readonly_ssh_probe.load_connection_config',
                   return_value=('fake@invalid','FAKE-ONLY')):
            row=probe_host(runner=runner,which=lambda name:'/fake/'+name)
        self.assertEqual(row['status'],'HOLD')
        self.assertEqual(row['reason'],'ssh_or_probe_exit_255')
        self.assertEqual(len(seen),1)

    def test_bad_response_fail_closed(self):
        with patch('arm_visual_servo_external.remote.host_readonly_ssh_probe.load_connection_config',
                   return_value=('fake@invalid','FAKE-ONLY')):
            row=probe_host(runner=lambda *args,**kwargs:FakeResult(stdout='not-json'),
                           which=lambda name:'/fake/'+name)
        self.assertEqual(row['status'],'HOLD')
        self.assertFalse(row['execution_allowed'])


if __name__=='__main__':unittest.main(verbosity=2)
