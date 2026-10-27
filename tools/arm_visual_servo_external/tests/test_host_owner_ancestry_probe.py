import json
import unittest
from unittest.mock import patch

from arm_visual_servo_external.remote.host_owner_ancestry_probe import (
    ANCESTRY_READ_ONLY, probe_ancestry,
)


class FakeResult:
    def __init__(self,code=0,stdout='{}'):
        self.returncode=code
        self.stdout=stdout


class AncestryProbeTests(unittest.TestCase):
    def test_fixed_root_read_only_payload_no_secrets_or_actions(self):
        seen=[]
        def runner(argv,**kwargs):
            seen.append((argv,kwargs))
            return FakeResult(stdout=json.dumps({
                'schema':'aurora-host-owner-ancestry-v1','status':'HOLD',
                'execution_allowed':False,'device_opened':False,
                'signals_sent':False,'hardware_queries':0,
                'owner_chain':[{'pid':1}],'scan_complete':False}))
        with patch('arm_visual_servo_external.remote.host_owner_ancestry_probe.load_connection_config',
                   return_value=('fake@invalid','FAKE-ONLY')):
            row=probe_ancestry(runner=runner,which=lambda x:'/fake/'+x)
        self.assertEqual(len(seen),1)
        argv,kw=seen[0]
        self.assertEqual(argv[-1],'sudo -n python3 -')
        self.assertIn('StrictHostKeyChecking=yes',argv)
        self.assertNotIn('FAKE-ONLY',' '.join(argv))
        self.assertEqual(kw['env']['SSHPASS'],'FAKE-ONLY')
        self.assertEqual(kw['input'],ANCESTRY_READ_ONLY)
        self.assertIn("os.stat('/dev/rrc')",kw['input'])
        self.assertNotIn("open('/dev/rrc'",kw['input'])
        self.assertNotIn('os.kill(',kw['input'])
        self.assertFalse(row['static_read_allowed'])

    def test_failure_no_retry(self):
        calls=[]
        def runner(argv,**kwargs):
            calls.append(argv)
            return FakeResult(code=1)
        with patch('arm_visual_servo_external.remote.host_owner_ancestry_probe.load_connection_config',
                   return_value=('fake@invalid','FAKE-ONLY')):
            row=probe_ancestry(runner=runner,which=lambda x:'/fake/'+x)
        self.assertEqual(row['status'],'HOLD')
        self.assertEqual(len(calls),1)


if __name__=='__main__':unittest.main(verbosity=2)
