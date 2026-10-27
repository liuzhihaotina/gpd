"""Constructor failure cleanup with actual threads and queue-only serial."""
import hashlib
import importlib.util
import sys
import threading
import types
import unittest
from unittest.mock import patch

from arm_visual_servo_external.protocol.sdk_overlay import make_overlay_class
from test_sdk_thread_lifecycle import QueueSerial, SDK, EXPECTED


class PartialInitTests(unittest.TestCase):
    def setUp(self):
        self.assertEqual(hashlib.sha256(SDK.read_bytes()).hexdigest(), EXPECTED)
        fake = types.ModuleType('serial')
        fake.Serial = QueueSerial
        stub = patch.dict(sys.modules, {'serial': fake})
        stub.start()
        self.addCleanup(stub.stop)
        spec = importlib.util.spec_from_file_location('partial_init_archived_sdk', SDK)
        sdk = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(sdk)
        self.sdk = sdk

    def assert_clean_failed_instance(self, board):
        self.assertFalse(board.port.is_open)
        self.assertEqual(board.port.close_count, 1)
        self.assertEqual(board.port.writes, [])
        self.assertTrue(board._external_stop.is_set())
        if board._external_thread is not None:
            board._external_thread.join(timeout=1.)
            self.assertFalse(board._external_thread.is_alive())
        board.close()  # Rollback close is idempotent.
        self.assertEqual(board.port.close_count, 1)

    def test_parent_failure_after_actual_receiver_started_closes(self):
        captured = []
        parent = self.sdk.Board
        class FailingBoard(parent):
            def __init__(self, *args, **kwargs):
                captured.append(self)
                super().__init__(*args, **kwargs)
                raise RuntimeError('injected after parent opened port and started thread')
        with self.assertRaisesRegex(RuntimeError, 'injected after parent'):
            make_overlay_class(FailingBoard)(device='/fake-queue-only')
        self.assert_clean_failed_instance(captured[0])

    def test_open_failure_after_port_assignment_closes(self):
        captured = []
        parent = self.sdk.Board
        class FailingSerial(QueueSerial):
            def open(self):
                self.is_open = True  # Model uncertain open result.
                raise OSError('injected open failure')
        class CaptureBoard(parent):
            def __init__(self, *args, **kwargs):
                captured.append(self)
                super().__init__(*args, **kwargs)
        with patch.object(sys.modules['serial'], 'Serial', FailingSerial):
            with self.assertRaisesRegex(OSError, 'injected open failure'):
                make_overlay_class(CaptureBoard)(device='/fake-queue-only')
        self.assert_clean_failed_instance(captured[0])

    def test_transport_setup_failure_cleans_actual_thread(self):
        captured = []
        parent = self.sdk.Board
        class CaptureBoard(parent):
            def __init__(self, *args, **kwargs):
                captured.append(self)
                super().__init__(*args, **kwargs)
        with patch('arm_visual_servo_external.protocol.sdk_overlay.OwnedTransport', side_effect=OSError('timeout setup failed')):
            with self.assertRaisesRegex(OSError, 'timeout setup failed'):
                make_overlay_class(CaptureBoard)(device='/fake-queue-only')
        self.assert_clean_failed_instance(captured[0])

    def test_close_failure_is_reported_as_uncertain_not_hidden(self):
        captured = []
        parent = self.sdk.Board
        class FailingSerial(QueueSerial):
            def close(self):
                raise OSError('injected close failure')
        class FailingBoard(parent):
            def __init__(self, *args, **kwargs):
                captured.append(self)
                super().__init__(*args, **kwargs)
                raise ValueError('init failed')
        with patch.object(sys.modules['serial'], 'Serial', FailingSerial):
            with self.assertRaisesRegex(RuntimeError, 'constructor cleanup uncertain'):
                make_overlay_class(FailingBoard)(device='/fake-queue-only')
        board = captured[0]
        self.assertIn('port_close_failed', board._external_cleanup_fault)
        self.assertTrue(board.port.is_open)
        if board._external_thread is not None:
            board._external_thread.join(timeout=1.)
            self.assertFalse(board._external_thread.is_alive())
        # Only fake-port test cleanup; no automatic constructor retry.
        QueueSerial.close(board.port)


if __name__ == '__main__':
    unittest.main(verbosity=2)
