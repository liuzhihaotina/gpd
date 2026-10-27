"""Remote Owner close behavior: fake board only; no SDK/device connection."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from arm_visual_servo_external.remote.remote_owner_process import Owner


class FakeBoard:
    def __init__(self, *, fail=False):
        self.fail = fail
        self.calls = 0

    def close(self):
        self.calls += 1
        if self.fail:
            raise TimeoutError('fake_receiver_not_joined')


class RemoteOwnerCloseTests(unittest.TestCase):
    def test_close_failure_does_not_claim_fd_release(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            owner = Owner(root/'owner.sock', root/'state.json')
            owner.board = FakeBoard(fail=True)
            owner.opened = True  # Simulate already-open fake board; no device I/O.
            with self.assertRaisesRegex(TimeoutError, 'fake_receiver_not_joined'):
                owner.close()
            state = json.loads((root/'state.json').read_text())
            self.assertEqual(state['phase'], 'fault')
            self.assertIsNone(state['fd_open'])
            self.assertFalse(state['thread_exited'])
            self.assertFalse(owner.closed)
            self.assertTrue(owner.opened)
            self.assertIn('owner_close_uncertain', owner.fault)
            self.assertEqual(owner.board.calls, 1)

    def test_success_close_without_device(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            owner = Owner(root/'owner.sock', root/'state.json')
            owner.board = FakeBoard()
            owner.opened = True
            row = owner.close()
            self.assertTrue(row['ok'])
            self.assertTrue(row['closed'])
            self.assertFalse(owner.opened)
            state = json.loads((root/'state.json').read_text())
            self.assertEqual(state['phase'], 'closed')
            self.assertFalse(state['fd_open'])
            self.assertEqual(owner.board.calls, 1)

    def test_real_read_still_hard_denied_even_if_fields_are_set(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            owner=Owner(root/'owner.sock',root/'state.json')
            owner.opened=True
            owner.reader=object()
            with self.assertRaisesRegex(RuntimeError,'production_owner_read_not_implemented'):
                owner.read(6,1)
            self.assertFalse(owner.journal.exists())

    def test_real_open_still_hard_denied(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            owner = Owner(root/'owner.sock', root/'state.json')
            with self.assertRaisesRegex(RuntimeError, 'production_owner_open_not_implemented'):
                owner.open()
            self.assertFalse(owner.opened)
            self.assertIsNone(owner.board)


if __name__ == '__main__':
    unittest.main(verbosity=2)
