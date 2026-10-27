"""Control-plane persistent-state integrity tests, no robot/device access."""
import json
import os
from pathlib import Path
import tempfile
import unittest

from arm_visual_servo_external.remote.remote_control_helper import (
    ControlError, Phase, StateStore, StaticControlHelper, PROTOCOL, DEVICE,
)
from arm_visual_servo_external.tools.fake.fake_remote_control_chain import (
    FakeHostOps, FakeSocketOwner,
)


class ControlStateIntegrityTests(unittest.TestCase):
    def test_symlink_state_fails_before_running_action(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            state_dir=root/'state'
            store=StateStore(state_dir)
            victim=root/'victim.json'
            victim.write_text('preserve\n')
            store.state_path.symlink_to(victim)
            owner=FakeSocketOwner(root)
            host=FakeHostOps(owner)
            helper=StaticControlHelper(host,store=store,synthetic=True)
            request={'protocol':PROTOCOL,'authorization_id':'AUTH',
                     'session_id':'SESSION','device_path':DEVICE,
                     'mode':'static_read_only','action':'verify_target',
                     'config_path':'/ws/docs/真机/tmp/commands/command_config.py'}
            result=helper.handle(request)
            self.assertFalse(result['ok'])
            self.assertEqual(host.calls,[])
            self.assertEqual(victim.read_text(),'preserve\n')
            self.assertTrue(store.state_path.is_symlink())

    def test_partial_state_does_not_restart_session(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            store=StateStore(root/'state')
            store.state_path.write_bytes(b'{"protocol":"aurora-static-control-v1"')
            owner=FakeSocketOwner(root)
            host=FakeHostOps(owner)
            helper=StaticControlHelper(host,store=store,synthetic=True)
            request={'protocol':PROTOCOL,'authorization_id':'AUTH',
                     'session_id':'SESSION','device_path':DEVICE,
                     'mode':'static_read_only','action':'verify_target',
                     'config_path':'/ws/docs/真机/tmp/commands/command_config.py'}
            result=helper.handle(request)
            self.assertFalse(result['ok'])
            self.assertEqual(host.calls,[])
            self.assertFalse(store.state_path.read_bytes().endswith(b'\n'))

    def test_deleted_state_after_start_stays_hold(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            store=StateStore(root/'state')
            owner=FakeSocketOwner(root)
            host=FakeHostOps(owner)
            helper=StaticControlHelper(host,store=store,synthetic=True)
            request={'protocol':PROTOCOL,'authorization_id':'AUTH',
                     'session_id':'SESSION','device_path':DEVICE,
                     'mode':'static_read_only','action':'verify_target',
                     'config_path':'/ws/docs/真机/tmp/commands/command_config.py'}
            self.assertTrue(helper.handle(request)['ok'])
            store.state_path.unlink()
            result=helper.handle({**request,'authorization_id':'NEW-AUTH',
                                  'session_id':'NEW-SESSION'})
            self.assertFalse(result['ok'])
            self.assertEqual(host.calls,['verify_target'])
            self.assertTrue(store.started_path.exists())
            self.assertFalse(store.state_path.exists())

    def test_replaced_lock_inode_blocks_state_read(self):
        with tempfile.TemporaryDirectory() as directory:
            store=StateStore(Path(directory)/'state')
            with store.locked():
                store.lock_path.unlink()
                store.lock_path.write_bytes(b'REPLACEMENT')
                with self.assertRaisesRegex(ControlError,'control_lock_replaced'):
                    store.load()

    def test_direct_load_without_lock_denied(self):
        with tempfile.TemporaryDirectory() as directory:
            store=StateStore(Path(directory)/'state')
            with self.assertRaisesRegex(ControlError,'control_lock_required'):
                store.load()

    def test_owner_socket_path_cannot_be_replaced_implicitly(self):
        from arm_visual_servo_external.remote.remote_owner_process import Owner
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            owner=Owner(root/'owner.sock',root/'state.json')
            victim=root/'victim'
            victim.write_text('preserve')
            owner.sock_path.symlink_to(victim)
            with self.assertRaisesRegex(RuntimeError,'owner_socket_already_exists'):
                owner.run()
            self.assertEqual(victim.read_text(),'preserve')


if __name__=='__main__':
    unittest.main(verbosity=2)
