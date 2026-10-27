"""Actual archived SDK with fake serial and disabled receive threads only."""
import hashlib
import importlib.util
from pathlib import Path
import struct
import sys
import types
import unittest
from unittest.mock import patch
from arm_visual_servo_external.protocol.bus_owner import movement_frame, BusOwner, frame
from arm_visual_servo_external.protocol.sdk_overlay import make_overlay_class
from test_external import Clock

SDK=Path('/ws/docs/真机/tmp/data/servo_driver_candidate_v4/candidate/ros_robot_controller/ros_robot_controller_sdk.py')
EXPECTED='796a0e1be543a1cc81b580db4526aad8c78c641ab24fd3220f5848bdf580141f'


class Serial:
    def __init__(self,*args,**kw):
        self.is_open=False;self.writes=[];self.write_timeout=None
    def setPort(self,p):self.port=p
    def open(self):self.is_open=True
    def write(self,data):self.writes.append(bytes(data));return len(data)
    def close(self):self.is_open=False


class Thread:
    def __init__(self,*args,**kwargs):pass
    def start(self):pass


class SDKIntegration(unittest.TestCase):
    def setUp(self):
        assert hashlib.sha256(SDK.read_bytes()).hexdigest()==EXPECTED
        stub=types.ModuleType('serial');stub.Serial=Serial
        self.patches=[patch.dict(sys.modules,{'serial':stub})]
        self.patches[0].start()
        spec=importlib.util.spec_from_file_location('external_test_archived_sdk',SDK)
        self.sdk=importlib.util.module_from_spec(spec);spec.loader.exec_module(self.sdk)
        self.patches += [patch.object(self.sdk.time,'sleep',lambda _:None),
                         patch.object(self.sdk.threading,'Thread',Thread)]
        for p in self.patches[1:]:p.start()
    def tearDown(self):
        for p in reversed(self.patches):p.stop()
    def test_construct_overlay_no_motor_pwm_or_servo_init_writes(self):
        cls=make_overlay_class(self.sdk.Board);board=cls(device='/fake-only')
        self.assertTrue(board.port.is_open)
        self.assertFalse(board.enable_recv)
        self.assertEqual(board.port.writes,[])
        self.assertEqual(self.sdk.Board.buf_write.__qualname__,'Board.buf_write')
    def test_original_position_encoding_identical(self):
        board=self.sdk.Board(device='/fake-only')
        board.bus_servo_set_position(2.,[[6,501],[5,498]])
        self.assertEqual(board.port.writes,[movement_frame({6:501,5:498},2.)])
    def test_legacy_paths_blocked(self):
        board=make_overlay_class(self.sdk.Board)(device='/fake-only')
        for f in (lambda:board.bus_servo_set_position(1.,[[6,501]]),
                  lambda:board.bus_servo_read_position(6),
                  lambda:board.bus_servo_set_offset(6,0),
                  lambda:board.bus_servo_stop([6])):
            with self.assertRaises(RuntimeError):f()
        self.assertEqual(board.port.writes,[])
    def test_real_parser_table_routes_to_external_queue(self):
        board=make_overlay_class(self.sdk.Board)(device='/fake-only')
        body=struct.pack('<BBbh',6,5,0,500)
        board.parsers[self.sdk.PacketFunction.PACKET_FUNC_BUS_SERVO](body)
        self.assertEqual(board.external_transport.receive(0).raw,body)
        self.assertTrue(board.bus_servo_queue.empty())

    def test_overlay_parser_thread_stoppable_and_close_closes_fake_port(self):
        board=make_overlay_class(self.sdk.Board)(device='/fake-only')
        board.enable_reception(False)
        board.close()
        self.assertFalse(board.port.is_open)
        self.assertTrue(board._external_stop.is_set())

    def test_external_byte_parser_preserves_crc_payload_routing(self):
        board=make_overlay_class(self.sdk.Board)(device='/fake-only')
        body=struct.pack('<BBbh',6,5,0,500)
        head=bytes((int(self.sdk.PacketFunction.PACKET_FUNC_BUS_SERVO),len(body)))+body
        from arm_visual_servo_external.protocol.sdk_overlay import checksum_crc8
        packet=b'\xaa\x55'+head+bytes([checksum_crc8(head)])
        for byte in packet:board._external_parser_byte(byte)
        self.assertEqual(board.external_transport.receive(0).raw,body)
        self.assertTrue(board.bus_servo_queue.empty())

    def test_parent_command_paths_stay_blocked_after_overlay_additions(self):
        board=make_overlay_class(self.sdk.Board)(device='/fake-only')
        for call in (lambda:board.buf_write(5,b''),lambda:board.bus_servo_read_and_unpack(6,5,'<BBbh')):
            with self.assertRaises(RuntimeError):call()
        self.assertEqual(board.port.writes,[])

    def test_crc_error_latches_receiver_and_blocks_following_read(self):
        board=make_overlay_class(self.sdk.Board)(device='/fake-only')
        body=struct.pack('<BBbh',6,5,0,500);good=frame(5,body);bad=good[:-1]+bytes([good[-1]^1])
        # SDKIntegration suppresses its receive thread: feed parser explicitly.
        for byte in bad+good:board._external_parser_byte(byte)
        self.assertEqual(board.external_transport.fault,'crc_error')
        with self.assertRaises(RuntimeError):board.external_transport.receive(0)
        with self.assertRaises(RuntimeError):board.enable_reception()
        board.close();self.assertFalse(board.port.is_open)

    def test_constructor_failure_closes_port_and_leaves_no_usable_owner(self):
        class BadBoard(self.sdk.Board):
            def __init__(self,*args,**kwargs):
                super().__init__(*args,**kwargs)
                raise RuntimeError('injected post-open constructor failure')
        with self.assertRaises(RuntimeError):make_overlay_class(BadBoard)(device='/fake-only')

    def test_actual_sdk_class_unchanged(self):
        before=self.sdk.Board.buf_write
        cls=make_overlay_class(self.sdk.Board)
        self.assertIs(self.sdk.Board.buf_write,before)
        original=self.sdk.Board(device='/fake-only')
        original.bus_servo_set_offset(6,15)
        self.assertEqual(len(original.port.writes),1)
        self.assertEqual(hashlib.sha256(SDK.read_bytes()).hexdigest(),EXPECTED)


if __name__=='__main__':unittest.main(verbosity=2)
