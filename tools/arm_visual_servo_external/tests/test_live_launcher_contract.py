import unittest
from arm_visual_servo_external.remote.live_launcher_contract import (FakeRemoteAdapter,Phase,RemoteLauncherSpec,
                                    RemoteStaticCoordinator,validate_spec)

class LiveContractTests(unittest.TestCase):
    def spec(self, **changes):
        d=dict(authorization_id='AUTH',session_id='SESSION');d.update(changes)
        return RemoteLauncherSpec(**d)
    def test_fake_remote_contract_runs_full_order_and_closes(self):
        adapter=FakeRemoteAdapter();result=RemoteStaticCoordinator(self.spec(),adapter).run()
        self.assertTrue(result['accepted']);self.assertEqual(result['phase'],'CLOSED')
        self.assertFalse(result['execution_allowed']);self.assertFalse(result['motion_authorized'])
        self.assertEqual([c[1] for c in adapter.calls if isinstance(c,tuple)],[6,5,4,3,2,1])
        self.assertEqual(adapter.calls[-1],'close_external_and_verify')
    def test_real_adapter_is_denied(self):
        class Real: synthetic=False
        result=RemoteStaticCoordinator(self.spec(),Real()).run()
        self.assertFalse(result['accepted']);self.assertIn('real_adapter_not_enabled',result['fault'])
    def test_failure_does_not_read_next_and_closes_if_open(self):
        adapter=FakeRemoteAdapter(fail='read_position_once')
        result=RemoteStaticCoordinator(self.spec(),adapter).run()
        self.assertFalse(result['accepted']);self.assertEqual(result['phase'],'HOLD')
        self.assertEqual([c for c in adapter.calls if isinstance(c,tuple)],[('read_position_once',6,1)])
        self.assertEqual(adapter.calls[-1],'close_external_and_verify')
    def test_open_failure_before_observed_still_requires_close_verification(self):
        adapter=FakeRemoteAdapter(fail='observe_external_owner')
        result=RemoteStaticCoordinator(self.spec(),adapter).run()
        self.assertFalse(result['accepted']);self.assertEqual(adapter.calls[-1],'close_external_and_verify')
    def test_close_failure_holds(self):
        adapter=FakeRemoteAdapter(fail='close_external_and_verify')
        result=RemoteStaticCoordinator(self.spec(),adapter).run()
        self.assertFalse(result['accepted']);self.assertIn('external_close_unverified',result['fault'])
    def test_spec_rejects_recovery_or_motion(self):
        for changes in ({'retries':1},{'motion_enabled':True},{'auto_resume':True},{'read_order':(1,2,3,4,5,6)}):
            self.assertFalse(validate_spec(self.spec(**changes))['accepted'])

if __name__=='__main__':unittest.main(verbosity=2)
