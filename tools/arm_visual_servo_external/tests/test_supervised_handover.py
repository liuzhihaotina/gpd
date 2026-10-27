import unittest
from arm_visual_servo_external.runtime.supervised_handover import (FakeStaticBackend,LauncherSpec,
                                  StaticHandoverLauncher,validate_launcher_spec)


class SupervisedHandoverTests(unittest.TestCase):
    def spec(self, **changes):
        values=dict(authorization_id='AUTH-1',session_id='SESSION-1',boot_id='BOOT-1',
                    device_path='fake-bus.regular-file')
        values.update(changes)
        return LauncherSpec(**values)

    def test_offline_spec_never_grants_io_or_motion(self):
        result=validate_launcher_spec(self.spec())
        self.assertTrue(result['accepted'])
        self.assertFalse(result['execution_allowed'])
        self.assertFalse(result['hardware_io_allowed'])
        self.assertFalse(result['motion_authorized'])

    def test_real_device_backend_is_denied(self):
        result=validate_launcher_spec(self.spec(backend='production',device_path='/dev/rrc'))
        self.assertFalse(result['accepted'])
        self.assertIn('production_backend_not_implemented',result['reasons'])
        self.assertIn('real_device_path_denied_by_offline_launcher',result['reasons'])

    def test_fake_handover_reads_strict_order_then_closes(self):
        backend=FakeStaticBackend()
        result=StaticHandoverLauncher(self.spec(),backend).run()
        self.assertTrue(result['accepted'])
        self.assertEqual(result['phase'],'OWNER_CLOSED')
        self.assertFalse(result['hardware_io_allowed'])
        self.assertFalse(result['motion_authorized'])
        reads=[call[1] for call in backend.calls if isinstance(call,tuple)]
        self.assertEqual(reads,[6,5,4,3,2,1])
        self.assertEqual(backend.calls[-1],'close_and_verify')
        self.assertTrue(backend.closed)

    def test_failure_stops_read_budget_and_closes(self):
        backend=FakeStaticBackend(fail='read_position_once')
        result=StaticHandoverLauncher(self.spec(),backend).run()
        self.assertFalse(result['accepted'])
        self.assertEqual(result['phase'],'HOLD')
        self.assertEqual([c for c in backend.calls if isinstance(c,tuple)], [('read_position_once',6,1)])
        self.assertEqual(backend.calls[-1],'close_and_verify')

    def test_partial_open_failure_still_runs_close_verification(self):
        class PartialOpen(FakeStaticBackend):
            def open_fake_bus(self):
                self.calls.append('open_fake_bus')
                self.opened=True
                raise OSError('open result uncertain')
        backend=PartialOpen()
        result=StaticHandoverLauncher(self.spec(),backend).run()
        self.assertEqual(result['phase'],'HOLD')
        self.assertTrue(backend.closed)
        self.assertEqual(backend.calls[-1],'close_and_verify')
        self.assertIn('open result uncertain',result['fault'])

    def test_close_failure_is_hold(self):
        backend=FakeStaticBackend(fail='close_and_verify')
        result=StaticHandoverLauncher(self.spec(),backend).run()
        self.assertFalse(result['accepted'])
        self.assertEqual(result['phase'],'HOLD')
        self.assertIn('close_not_verified',result['fault'])

    def test_no_backend_provenance_no_open(self):
        class Unknown: synthetic=False
        backend=Unknown()
        result=StaticHandoverLauncher(self.spec(),backend).run()
        self.assertFalse(result['accepted'])
        self.assertIn('backend_provenance_missing',result['fault'])

    def test_launcher_is_one_shot(self):
        launcher=StaticHandoverLauncher(self.spec(),FakeStaticBackend())
        launcher.run()
        with self.assertRaises(RuntimeError): launcher.run()

if __name__=='__main__': unittest.main(verbosity=2)
