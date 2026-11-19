#!/usr/bin/env python3
"""Offline v4 service-handler tests; fake ROS objects and fake board only."""
import ast
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import types
import unittest
from bounded_servo_readonly import ReadResult, POSITION, OFFSET
from prepare_servo_driver_v4 import prepare_v4
from servo_read_one_request import validate_one_request


def cmd(sid=6, **flags):
    fields = ('get_id','get_position','get_offset','get_voltage','get_temperature',
              'get_position_limit','get_voltage_limit','get_max_temperature_limit','get_torque_state')
    return types.SimpleNamespace(id=sid, **{f:flags.get(f,0) for f in fields})


class Board:
    def __init__(self): self.calls=[]; self.error=None; self.override=None
    def bus_servo_read_diagnostic(self,sid,command,timeout_s):
        self.calls.append((sid,command,timeout_s))
        if self.error: raise self.error
        return self.override or ReadResult(sid,command,'matching_reply_received',
            value=493 if command==POSITION else -12, wire_id_command_matched=True)


class V4Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp=tempfile.TemporaryDirectory(); cls.path=Path(cls.temp.name)/'bundle'
        cls.manifest=prepare_v4(cls.path)
        package=cls.path/'candidate/ros_robot_controller'
        name='_offline_v4'; pkg=types.ModuleType(name);pkg.__path__=[str(package)];sys.modules[name]=pkg
        for mod in ('bounded_servo_readonly','servo_read_one_request'):
            spec=importlib.util.spec_from_file_location(name+'.'+mod,package/(mod+'.py'))
            module=importlib.util.module_from_spec(spec);sys.modules[spec.name]=module;spec.loader.exec_module(module)
        tree=ast.parse((package/'ros_robot_controller_node.py').read_text())
        node=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='RosRobotController')
        fn=next(n for n in node.body if isinstance(n,ast.FunctionDef) and n.name=='read_one_diagnostic')
        env={'__package__':name,'BusServoState':types.SimpleNamespace,'String':types.SimpleNamespace,
             'json':json,'time':__import__('time')}
        exec(compile(ast.Module(body=[fn],type_ignores=[]),'<handler>','exec'),env)
        cls.handler=staticmethod(env['read_one_diagnostic'])
        cls.node_ast=node

    @classmethod
    def tearDownClass(cls):
        for k in list(sys.modules):
            if k.startswith('_offline_v4'): del sys.modules[k]
        cls.temp.cleanup()

    def run_request(self,commands,board=None):
        b=board or Board();logs=[]
        node=types.SimpleNamespace(board=b,diagnostic_result_pub=types.SimpleNamespace(publish=lambda m:logs.append(json.loads(m.data))))
        response=types.SimpleNamespace(success=None,state=None)
        result=self.handler(node,types.SimpleNamespace(cmd=commands),response)
        self.assertEqual(len(logs),1)
        return result,b,logs[0]

    def test_every_axis_one_query_position_and_offset(self):
        for sid in range(1,7):
            for flag,command,value in [('get_position',POSITION,493),('get_offset',OFFSET,-12)]:
                r,b,log=self.run_request([cmd(sid,**{flag:1})])
                self.assertTrue(r.success)
                self.assertEqual(b.calls,[(sid,command,.3)])
                self.assertEqual(r.state[0].present_id,[sid])
                self.assertEqual(getattr(r.state[0],'position' if command==POSITION else 'offset'),[value])
                self.assertFalse(log['target_cache_used'])
                self.assertFalse(log['physical_arrival_verified'])

    def test_empty_batch_broadcast_combined_flags_never_send(self):
        cases=[[],[cmd(1,get_position=1),cmd(2,get_position=1)],
            [cmd(254,get_position=1)],[cmd(0,get_position=1)],[cmd(7,get_position=1)],
            [cmd(6)],[cmd(6,get_position=1,get_offset=1)],
            [cmd(6,get_position=1,get_voltage=1)],[cmd(6,get_position=2)],
            [cmd(6,get_position=True)]]
        for commands in cases:
            r,b,log=self.run_request(commands)
            self.assertFalse(r.success);self.assertEqual(r.state,[]);self.assertEqual(b.calls,[])
            self.assertEqual(log['status'],'invalid_request_no_send')
            self.assertFalse(log['hardware_query_attempted'])

    def test_each_other_flag_rejected(self):
        for flag in ('get_id','get_voltage','get_temperature','get_position_limit',
                     'get_voltage_limit','get_max_temperature_limit','get_torque_state'):
            with self.assertRaises(ValueError):validate_one_request([cmd(1,get_position=1,**{flag:1})])

    def test_timeout_mismatch_and_cached_result_not_typed_success(self):
        for result in [ReadResult(6,POSITION,'timeout_after_send'),
                       ReadResult(5,POSITION,'matching_reply_received',value=500,wire_id_command_matched=True),
                       ReadResult(6,OFFSET,'matching_reply_received',value=5,wire_id_command_matched=True),
                       ReadResult(6,POSITION,'matching_reply_received',value=1001,wire_id_command_matched=True),
                       ReadResult(6,POSITION,'matching_reply_received',value=500,wire_id_command_matched=True,target_cache_used=True)]:
            b=Board();b.override=result;r,b,log=self.run_request([cmd(get_position=1)],b)
            self.assertFalse(r.success);self.assertEqual(r.state,[]);self.assertIsNone(log['value'])
            self.assertEqual(len(b.calls),1)

    def test_exception_never_retry(self):
        b=Board();b.error=TimeoutError('simulated')
        r,b,log=self.run_request([cmd(get_position=1)],b)
        self.assertFalse(r.success);self.assertEqual(len(b.calls),1)
        self.assertEqual(log['status'],'diagnostic_exception');self.assertIsNone(log['value'])

    def test_default_off_and_no_new_motion_or_serial_code(self):
        self.assertFalse(self.manifest['diagnostic_mode_default'])
        self.assertFalse(self.manifest['deployment_allowed'])
        methods={n.name:n for n in self.node_ast.body if isinstance(n,ast.FunctionDef)}
        text=ast.unparse(methods['read_one_diagnostic'])
        for forbidden in ('set_position','set_offset','save_offset','set_torque','serial.Serial','for sid','while '):
            self.assertNotIn(forbidden,text)
        self.assertIn('if enabled:',ast.unparse(methods['__init__']))


if __name__=='__main__':unittest.main()
