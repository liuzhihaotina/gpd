"""Actual SDK + real Python receive thread + fake queue-based serial only."""
import hashlib
import importlib.util
from pathlib import Path
import queue
import struct
import sys
import threading
import time
import types
import unittest
from unittest.mock import patch

from arm_visual_servo_external.protocol.bus_owner import frame
from arm_visual_servo_external.protocol.sdk_overlay import make_overlay_class

SDK = Path('/ws/docs/真机/tmp/data/servo_driver_candidate_v4/candidate/ros_robot_controller/ros_robot_controller_sdk.py')
EXPECTED = '796a0e1be543a1cc81b580db4526aad8c78c641ab24fd3220f5848bdf580141f'


class QueueSerial:
    """No /dev access: read/cancel use Python Queue only."""
    def __init__(self, *args, **kwargs):
        self.is_open = False
        self.incoming = queue.Queue()
        self.writes = []
        self.timeout = .05
        self.close_count = 0
        self.fail_read = False
    def setPort(self, port):
        self.port = port
    def open(self):
        self.is_open = True
    def write(self, data):
        self.writes.append(bytes(data))
        return len(data)
    def read(self):
        if self.fail_read:
            raise OSError('injected queue-serial read failure')
        try:
            return self.incoming.get(timeout=self.timeout)
        except queue.Empty:
            return b''
    def cancel_read(self):
        self.incoming.put(b'')
    def close(self):
        self.is_open = False
        self.close_count += 1


class SDKThreadLifecycleTests(unittest.TestCase):
    def setUp(self):
        self.assertEqual(hashlib.sha256(SDK.read_bytes()).hexdigest(), EXPECTED)
        serial = types.ModuleType('serial')
        serial.Serial = QueueSerial
        stub = patch.dict(sys.modules, {'serial': serial})
        stub.start()
        self.addCleanup(stub.stop)
        spec = importlib.util.spec_from_file_location('thread_test_archived_sdk', SDK)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        self.board = make_overlay_class(module.Board)(device='/fake-queue-only')
        self.addCleanup(self.board.close)
        deadline = time.monotonic() + 1.
        while self.board._external_thread is None and time.monotonic() < deadline:
            time.sleep(.001)
        self.assertIsNotNone(self.board._external_thread)
        self.assertIsInstance(self.board._external_thread, threading.Thread)

    def test_receive_shutdown_and_close_prevent_later_writes(self):
        b = self.board
        b.enable_reception()
        payload = struct.pack('<BBbh', 6, 5, 0, 595)
        b.port.incoming.put(frame(5, payload))
        self.assertEqual(b.external_transport.receive(1.).raw, payload)
        b.close()
        b.close()
        self.assertFalse(b._external_thread.is_alive())
        self.assertTrue(b._external_done.is_set())
        self.assertFalse(b.port.is_open)
        self.assertEqual(b.port.close_count, 1)
        self.assertEqual(b.port.writes, [])
        with self.assertRaises(RuntimeError):
            b.enable_reception()
        with self.assertRaises(RuntimeError):
            b.external_transport.write(b'forbidden', time.monotonic()+.1)
        self.assertEqual(b.port.writes, [])

    def test_bad_crc_latches_even_when_valid_reply_follows(self):
        payload = struct.pack('<BBbh', 5, 5, 0, 596)
        good = frame(5, payload)
        bad = good[:-1] + bytes([good[-1] ^ 1])
        self.board.enable_reception()
        self.board.port.incoming.put(bad + good)
        self.assertTrue(self.board._external_done.wait(1.))
        self.assertEqual(self.board.external_transport.fault,'crc_error')
        with self.assertRaises(RuntimeError):
            self.board.external_transport.receive(0)
        with self.assertRaises(RuntimeError):
            self.board.external_transport.write(b'forbidden',time.monotonic()+.1)
        self.assertEqual(self.board.port.writes,[])

    def test_receive_exception_latches_and_can_close(self):
        b = self.board
        b.port.fail_read = True
        b.enable_reception()
        self.assertTrue(b._external_done.wait(1.))
        self.assertIn('receiver_failed:', b.external_transport.fault)
        with self.assertRaises(RuntimeError):
            b.external_transport.receive(0)
        with self.assertRaises(RuntimeError):
            b.enable_reception()
        b.close()
        self.assertFalse(b.port.is_open)
        self.assertEqual(b.port.writes, [])


if __name__ == '__main__':
    unittest.main(verbosity=2)
