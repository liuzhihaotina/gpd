"""Control-plane side-effect budget tests, fake HostOps only."""
from pathlib import Path
import tempfile
import unittest

from arm_visual_servo_external.remote.remote_control_helper import (
    DEVICE, PROTOCOL, Phase, StateStore, StaticControlHelper,
)
from arm_visual_servo_external.tools.fake.fake_remote_control_chain import (
    FakeHostOps, FakeSocketOwner,
)


def request(action, **fields):
    return {'protocol':PROTOCOL,'authorization_id':'FAKE-AUTH',
            'session_id':'FAKE-SESSION','device_path':DEVICE,
            'mode':'static_read_only','action':action,**fields}


class SideEffectBudgetTests(unittest.TestCase):
    def setup_case(self, root, **faults):
        owner=FakeSocketOwner(root)
        ops=FakeHostOps(owner,**faults)
        helper=StaticControlHelper(ops,store=StateStore(root/'state'),synthetic=True)
        self.assertTrue(helper.handle(request('verify_target',
            config_path='/ws/docs/真机/tmp/commands/command_config.py'))['ok'])
        self.assertTrue(helper.handle(request('observe_original_owner'))['ok'])
        return owner,ops,helper

    def test_quiesce_failure_consumes_attempt_and_never_retries(self):
        with tempfile.TemporaryDirectory() as directory:
            owner,ops,helper=self.setup_case(Path(directory),fail_quiesce=True)
            self.assertFalse(helper.handle(request('quiesce_original_and_upstream'))['ok'])
            with helper.store.locked():state=helper.store.load()
            self.assertTrue(state.quiesce_attempted)
            self.assertEqual(state.phase,Phase.HOLD.value)
            self.assertFalse(helper.handle(request('quiesce_original_and_upstream'))['ok'])
            self.assertEqual(ops.calls.count('quiesce_original_and_upstream'),1)
            self.assertFalse(owner.thread.is_alive())

    def test_park_failure_consumes_attempt_before_second_spawn(self):
        with tempfile.TemporaryDirectory() as directory:
            owner,ops,helper=self.setup_case(Path(directory),fail_park=True)
            self.assertTrue(helper.handle(request('quiesce_original_and_upstream'))['ok'])
            self.assertTrue(helper.handle(request('verify_global_fd_clear'))['ok'])
            self.assertFalse(helper.handle(request('launch_external_parked'))['ok'])
            with helper.store.locked():state=helper.store.load()
            self.assertTrue(state.park_attempted)
            self.assertEqual(state.phase,Phase.HOLD.value)
            self.assertFalse(helper.handle(request('launch_external_parked'))['ok'])
            self.assertEqual(ops.calls.count('launch_external_parked'),1)
            self.assertFalse(owner.thread.is_alive())

    def test_close_failure_consumes_attempt_and_never_repeats(self):
        with tempfile.TemporaryDirectory() as directory:
            owner,ops,helper=self.setup_case(Path(directory),fail_close=True)
            try:
                for action in ('quiesce_original_and_upstream','verify_global_fd_clear',
                               'launch_external_parked','authorize_external_open',
                               'observe_external_owner'):
                    self.assertTrue(helper.handle(request(action))['ok'])
                self.assertFalse(helper.handle(request('close_external_and_verify'))['ok'])
                with helper.store.locked():state=helper.store.load()
                self.assertTrue(state.open_attempted)
                self.assertTrue(state.close_attempted)
                self.assertEqual(state.phase,Phase.HOLD.value)
                self.assertFalse(helper.handle(request('close_external_and_verify'))['ok'])
                self.assertEqual(ops.calls.count('close_owner_and_verify'),1)
            finally:
                owner.stop()  # fake regular-file cleanup only; no production retry


if __name__=='__main__':
    unittest.main(verbosity=2)
