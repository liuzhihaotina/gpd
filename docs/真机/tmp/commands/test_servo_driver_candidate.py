#!/usr/bin/env python3
"""Candidate SDK integration tests using fake serial only; no ROS or hardware."""
import ast
import importlib.util
import json
from pathlib import Path
import struct
import sys
import tempfile
import threading
import types
import unittest
from unittest.mock import patch
from prepare_servo_driver_patch import prepare


class FakeSerial:
    def __init__(self,*args,**kwargs):
        self.write_timeout=None;self.writes=[];self.opened=False;self.response=None
        self.raise_write=False;self.partial=False
    def setPort(self,device):self.device=device
    def open(self):self.opened=True
    def write(self,data):
        if self.raise_write:raise TimeoutError('fake serial timeout')
        self.writes.append(bytes(data))
        if self.response:self.response(bytes(data))
        return len(data)-1 if self.partial else len(data)


class NoThread:
    def __init__(self,*args,**kwargs):pass
    def start(self):pass


class CandidateTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp=tempfile.TemporaryDirectory();cls.output=Path(cls.tmp.name)/'bundle'
        cls.manifest=prepare(cls.output)
        cls.package_name='_offline_servo_candidate'
        pkg=types.ModuleType(cls.package_name);pkg.__path__=[str(cls.output/'candidate/ros_robot_controller')]
        sys.modules[cls.package_name]=pkg
        # Import only SDK with fake serial; never import or instantiate ROS node.
        serial=types.ModuleType('serial');serial.Serial=FakeSerial
        path=cls.output/'candidate/ros_robot_controller/ros_robot_controller_sdk.py'
        spec=importlib.util.spec_from_file_location(cls.package_name+'.ros_robot_controller_sdk',path)
        cls.sdk=importlib.util.module_from_spec(spec)
        sys.modules[spec.name]=cls.sdk
        with patch.dict(sys.modules,{'serial':serial}):spec.loader.exec_module(cls.sdk)

    @classmethod
    def tearDownClass(cls):
        for name in list(sys.modules):
            if name.startswith(cls.package_name):del sys.modules[name]
        cls.tmp.cleanup()

    def board(self,enabled=True):
        with patch.object(self.sdk.threading,'Thread',NoThread),patch.object(self.sdk.time,'sleep',lambda _:None):
            return self.sdk.Board(diagnostic_readback=enabled)

    def test_default_mode_retains_original_frame_bytes(self):
        b=self.board(False)
        self.assertIsNone(b._diagnostic_readback)
        self.assertIsNone(b.port.write_timeout)
        b.bus_servo_set_position(.5,[[6,500]])
        frame=b.port.writes[-1]
        payload=bytes([1,244,1,1])+struct.pack('<BH',6,500)
        body=bytes([5,len(payload)])+payload
        self.assertEqual(frame,bytes([0xAA,0x55])+body+bytes([self.sdk.checksum_crc8(body)]))

    def test_existing_port_and_annotated_payload_read(self):
        b=self.board();port=b.port
        def respond(frame):
            if frame[2:]==bytes([5,2,5,6,self.sdk.checksum_crc8(bytes([5,2,5,6]))]):
                b.packet_report_serial_servo(struct.pack('<BBbh',6,5,0,493))
        port.response=respond
        result=b.bus_servo_read_diagnostic(6,5,timeout_s=.05)
        self.assertIs(b.port,port)
        self.assertEqual(result.value,493)
        self.assertEqual(result.status,'matching_reply_received')
        self.assertFalse(result.hardware_sample_freshness_proven)
        self.assertEqual(len(port.writes),1)
        self.assertGreater(b._diagnostic_readback.rx_packets,0)

    def test_wrong_reply_does_not_become_target_or_valid_value(self):
        b=self.board()
        b.port.response=lambda _:b.packet_report_serial_servo(struct.pack('<BBbh',5,5,0,500))
        result=b.bus_servo_read_diagnostic(6,5,timeout_s=.01)
        self.assertEqual(result.status,'timeout_after_send')
        self.assertIsNone(result.value)
        count=len(b.port.writes)
        self.assertEqual(b.bus_servo_read_diagnostic(6,5,timeout_s=.01).status,'session_uncertain_no_send')
        self.assertEqual(len(b.port.writes),count)

    def test_old_reads_and_torque_reader_disabled_without_queries(self):
        b=self.board()
        for method in ('bus_servo_read_id','bus_servo_read_offset','bus_servo_read_position',
                       'bus_servo_read_vin','bus_servo_read_temp','bus_servo_read_temp_limit',
                       'bus_servo_read_angle_limit','bus_servo_read_vin_limit','bus_servo_read_torque_state'):
            self.assertIsNone(getattr(b,method)(6),method)
        backend=self.sdk.BusServoTorqueBackend(b)
        self.assertIsNone(backend.read_torque_state(6))
        self.assertEqual(b.port.writes,[])

    def test_partial_write_latches_all_writes_and_never_retries(self):
        b=self.board();b.port.partial=True
        result=b.bus_servo_read_diagnostic(6,5,timeout_s=.05)
        self.assertIsNone(result.value)
        self.assertTrue(b._diagnostic_readback.write_fault)
        with self.assertRaises(RuntimeError):b.set_led(0,0,0,0)
        self.assertEqual(len(b.port.writes),1)

    def test_write_timeout_is_finite_and_original_command_payload_unchanged(self):
        b=self.board()
        self.assertEqual(b.port.write_timeout,.1)
        b.set_led(0,0,1,1)
        self.assertLessEqual(b.port.write_timeout,.1)
        frame=b.port.writes[-1]
        body=bytes([1,7])+struct.pack('<BHHH',1,0,0,1)
        self.assertEqual(frame,bytes([0xAA,0x55])+body+bytes([self.sdk.checksum_crc8(body)]))
        with self.assertRaises(RuntimeError):b.bus_servo_set_position(.5,[[6,500]])
        with self.assertRaises(RuntimeError):b.bus_servo_enable_torque(6,True)
        with self.assertRaises(RuntimeError):b.bus_servo_stop([6])
        self.assertEqual(len(b.port.writes),1)

    def test_queue_overflow_blocks_read_without_new_transmission(self):
        b=self.board()
        for _ in range(65):b.packet_report_serial_servo(struct.pack('<BBbh',6,5,0,500))
        self.assertTrue(b._diagnostic_readback.overflow)
        result=b.bus_servo_read_diagnostic(6,5,timeout_s=.01)
        self.assertIsNone(result.value)
        self.assertEqual(b.port.writes,[])

    def test_response_error_not_success_and_offset_signed(self):
        b=self.board()
        b.port.response=lambda _:b.packet_report_serial_servo(struct.pack('<BBbb',6,0x22,0,-12))
        self.assertEqual(b.bus_servo_read_diagnostic(6,0x22,timeout_s=.05).value,-12)
        b.port.response=lambda _:b.packet_report_serial_servo(struct.pack('<BBbh',6,5,-1,500))
        self.assertEqual(b.bus_servo_read_diagnostic(6,5,timeout_s=.05).status,'device_error')

    def test_node_read_services_are_opt_in_no_motion_in_handlers(self):
        path=self.output/'candidate/ros_robot_controller/ros_robot_controller_node.py'
        tree=ast.parse(path.read_text())
        node=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='RosRobotController')
        methods={n.name:n for n in node.body if isinstance(n,ast.FunctionDef)}
        for name in ('read_position_diagnostic','read_offset_diagnostic','_diagnostic_read'):
            text=ast.unparse(methods[name])
            self.assertNotIn('set_position',text)
            self.assertNotIn('set_torque',text)
        text=ast.unparse(methods['__init__'])
        self.assertIn("self.declare_parameter('diagnostic_readback', False, readonly)",text)
        self.assertIn('if enabled:',text)
        # Startup writes remain; restarting whole node is NOT read-only.
        self.assertIn('self.board.pwm_servo_set_offset(1, 0)',text)
        self.assertFalse(self.manifest['deployment_allowed'])

    def test_new_reader_rejects_motion_command_before_write(self):
        b=self.board()
        for command in (1,0x0B,0x0C,0x23):
            with self.assertRaises(ValueError):b.bus_servo_read_diagnostic(6,command)
        self.assertEqual(b.port.writes,[])


if __name__=='__main__':unittest.main()
