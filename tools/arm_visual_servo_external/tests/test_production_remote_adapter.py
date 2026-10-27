import unittest
from arm_visual_servo_external.remote.production_remote_adapter import (
    FakeRemoteOps, LiveCapability, LiveCapabilityError,
    OfflineRemoteAdapter, ProductionRemoteAdapter,
)


class AdapterBoundaryTests(unittest.TestCase):
    def capability(self, **changes):
        fields=dict(authorization_id='FAKE-AUTH',session_id='FAKE-SESSION',
                    target='fake@invalid',enabled=True)
        fields.update(changes)
        return LiveCapability(**fields)

    def test_production_constructor_denied_even_with_forged_flags(self):
        class ClaimedLive(FakeRemoteOps):
            synthetic=False
            live_capability=True
        for ops in (FakeRemoteOps(),ClaimedLive()):
            with self.assertRaisesRegex(LiveCapabilityError,'authenticated_live_backend_not_implemented'):
                ProductionRemoteAdapter(ops=ops,capability=self.capability())
            self.assertEqual(ops.calls,[])

    def test_offline_requires_exact_fake_class_and_enabled_scope(self):
        with self.assertRaises(LiveCapabilityError):
            OfflineRemoteAdapter(ops=FakeRemoteOps(),capability=self.capability(enabled=False))
        with self.assertRaises(LiveCapabilityError):
            OfflineRemoteAdapter(ops=object(),capability=self.capability())
        class ClaimedFake(FakeRemoteOps):
            synthetic=True
        with self.assertRaisesRegex(LiveCapabilityError,'exact_fake_remote_ops_required'):
            OfflineRemoteAdapter(ops=ClaimedFake(),capability=self.capability())

    def progress(self, ops):
        adapter=OfflineRemoteAdapter(ops=ops,capability=self.capability())
        self.assertTrue(adapter.verify_target('ROBOT_SSH_TARGET','config.py'))
        original=adapter.observe_original_owner('/dev/rrc')
        self.assertTrue(original['valid'])
        self.assertTrue(original['synthetic'])
        self.assertTrue(adapter.quiesce_original_and_upstream(original))
        self.assertTrue(adapter.verify_global_fd_clear('/dev/rrc'))
        self.assertTrue(adapter.launch_external_parked('FAKE-SESSION'))
        self.assertTrue(adapter.authorize_external_open('FAKE-AUTH'))
        self.assertTrue(adapter.observe_external_owner('/dev/rrc'))
        return adapter

    def test_offline_order_and_simulated_source(self):
        ops=FakeRemoteOps()
        adapter=self.progress(ops)
        for sequence,sid in enumerate((6,5,4,3,2,1),1):
            row=adapter.read_position_once(sid,sequence)
            self.assertEqual(row['source'],'synthetic_simulated_reply')
            self.assertIs(row['synthetic'],True)
        self.assertTrue(adapter.close_external_and_verify('/dev/rrc'))
        self.assertTrue(ops.closed)
        bad=self.progress(FakeRemoteOps())
        with self.assertRaisesRegex(LiveCapabilityError,'read_order_invalid'):
            bad.read_position_once(5,1)
        self.assertTrue(bad.close_external_and_verify('/dev/rrc'))

    def test_offline_rejects_fake_hardware_provenance_and_false_synthetic(self):
        for failure, reason in (('synthetic_source','synthetic_source_not_proven'),
                                ('synthetic_false','synthetic_reply_required')):
            with self.subTest(failure=failure):
                adapter=self.progress(FakeRemoteOps(fail=failure))
                with self.assertRaisesRegex(LiveCapabilityError,reason):
                    adapter.read_position_once(6,1)
                self.assertTrue(adapter.close_external_and_verify('/dev/rrc'))

    def test_cleanup_after_failed_owner_observation(self):
        ops=FakeRemoteOps(fail='observe_external_owner')
        adapter=OfflineRemoteAdapter(ops=ops,capability=self.capability())
        adapter.verify_target('ROBOT_SSH_TARGET','config.py')
        original=adapter.observe_original_owner('/dev/rrc')
        adapter.quiesce_original_and_upstream(original)
        adapter.verify_global_fd_clear('/dev/rrc')
        adapter.launch_external_parked('FAKE-SESSION')
        adapter.authorize_external_open('FAKE-AUTH')
        self.assertFalse(adapter.observe_external_owner('/dev/rrc'))
        self.assertTrue(adapter.close_external_and_verify('/dev/rrc'))


if __name__=='__main__':unittest.main(verbosity=2)
