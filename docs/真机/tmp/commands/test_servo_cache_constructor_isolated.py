#!/usr/bin/env python3
"""Local constructor/callback integration with fake ROS transport only.

Loads complete archived modules, including their imports. No DDS, real ROS node,
thread, serial, network or robot process is started. Not a real ROS launch test.
"""
import copy
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import patch

import yaml

ROOT=Path('/ws/docs/真机/tmp/data/gripper_startup_source_audit_20261022')
JOINT=Path('/ws/docs/真机/tmp/data/servo_feedback_source_audit_v1/joint_position_runtime.py')
KIN=Path('/ws/docs/真机/tmp/data/servo_feedback_source_audit_v1/kinematics_runtime.py')


class Message:
    def __init__(self,**kw):
        self.header=types.SimpleNamespace(stamp=None,frame_id='')
        self.name=[];self.position=[];self.servo_state=[]
        self.duration=1.;self.position_unit='pulse'
        self.__dict__.update(kw)


class Publisher:
    def __init__(self,topic):self.topic=topic;self.messages=[]
    def publish(self,m):self.messages.append(copy.deepcopy(m))


class FakeTime:
    def __init__(self,seconds=0):self.nanoseconds=int(seconds*1e9)
    def to_msg(self):return types.SimpleNamespace(sec=self.nanoseconds//10**9,nanosec=self.nanoseconds%10**9)
    @classmethod
    def from_msg(cls,m):return cls(m.sec+m.nanosec/1e9)
    def __add__(self,other):return FakeTime((self.nanoseconds+other.nanoseconds)/1e9)
    def __sub__(self,other):return FakeTime((self.nanoseconds-other.nanoseconds)/1e9)
    def __lt__(self,other):return self.nanoseconds<other.nanoseconds
    def __gt__(self,other):return self.nanoseconds>other.nanoseconds


class Clock:
    def __init__(self):self.tick=0
    def now(self):self.tick+=1;return FakeTime(self.tick*.01)


class FakeNode:
    params={}
    def __init__(self,*args,**kw):
        self.publishers=[];self.clients=[];self.services=[];self.subscriptions=[]
        self.clock=Clock()
    def get_parameter(self,name):return types.SimpleNamespace(value=self.params.get(name))
    def get_parameters_by_prefix(self,prefix):
        return {k[len(prefix)+1:]:types.SimpleNamespace(value=v)
                for k,v in self.params.items() if k.startswith(prefix+'.')}
    def create_publisher(self,typ,topic,*args):
        p=Publisher(topic);self.publishers.append(p);return p
    def create_client(self,typ,topic,**kw):
        self.clients.append(topic)
        return types.SimpleNamespace(wait_for_service=lambda:True)
    def create_service(self,typ,topic,callback):self.services.append((topic,callback))
    def create_subscription(self,typ,topic,callback,*args):self.subscriptions.append((topic,callback))
    def get_clock(self):return self.clock
    def get_namespace(self):return '/'
    def get_logger(self):return types.SimpleNamespace(**{n:lambda *args:None for n in ('info','debug','error')})


class FakeThread:
    created=[]
    def __init__(self,target,**kw):self.target=target;self.created.append(self)
    def start(self):pass


class Follow:
    @staticmethod
    def Feedback():
        return types.SimpleNamespace(joint_names=[],desired=Message(),actual=Message(),error=Message())
    @staticmethod
    def Result():return types.SimpleNamespace(error_code=0,INVALID_GOAL=-1)


class FakeActionServer:
    def __init__(self,node,typ,name,callback):self.name=name;self.callback=callback


class EndPublishCycle(Exception):pass


def module(name,**attrs):
    m=types.ModuleType(name);m.__dict__.update(attrs);return m


def load(name,path):
    spec=importlib.util.spec_from_file_location(name,path)
    obj=importlib.util.module_from_spec(spec);sys.modules[name]=obj;spec.loader.exec_module(obj)
    return obj


def flatten(data,prefix=''):
    result={}
    for k,v in data.items():
        key=prefix+'.'+k if prefix else k
        if isinstance(v,dict):result.update(flatten(v,key))
        else:result[key]=v
    return result


class Harness:
    def __init__(self,candidate=True):
        params=yaml.safe_load((ROOT/'5_servo_controller.yaml').read_text())['/**']['ros__parameters']
        FakeNode.params=flatten(params);FakeNode.params['base_frame']=''
        FakeThread.created=[]
        fake_modules={
            'rclpy':module('rclpy',init=lambda:None),
            'rclpy.node':module('rclpy.node',Node=FakeNode),
            'rclpy.executors':module('rclpy.executors',MultiThreadedExecutor=object),
            'rclpy.callback_groups':module('rclpy.callback_groups',ReentrantCallbackGroup=object),
            'rclpy.action':module('rclpy.action',ActionServer=FakeActionServer),
            'rclpy.duration':module('rclpy.duration',Duration=FakeTime),
            'rclpy.time':module('rclpy.time',Time=FakeTime),
            'threading':module('threading',Thread=FakeThread),
            'sensor_msgs':module('sensor_msgs'),
            'sensor_msgs.msg':module('sensor_msgs.msg',JointState=Message),
            'std_srvs':module('std_srvs'),
            'std_srvs.srv':module('std_srvs.srv',Trigger=object),
            'control_msgs':module('control_msgs'),
            'control_msgs.action':module('control_msgs.action',FollowJointTrajectory=Follow),
            'servo_controller_msgs':module('servo_controller_msgs'),
            'servo_controller_msgs.msg':module('servo_controller_msgs.msg',ServosPosition=Message,
                ServoPosition=Message,ServoState=Message,ServoStateList=Message),
            'ros_robot_controller_msgs':module('ros_robot_controller_msgs'),
            'ros_robot_controller_msgs.msg':module('ros_robot_controller_msgs.msg',
                ServoPosition=Message,ServosPosition=Message,GetBusServoCmd=Message),
            'ros_robot_controller_msgs.srv':module('ros_robot_controller_msgs.srv',GetBusServoState=object),
            'servo_controller':module('servo_controller'),
        }
        self.context=patch.dict(sys.modules,fake_modules);self.context.__enter__()
        try:
            load('servo_controller.joint_position_controller',JOINT)
            load('servo_controller.joint_trajectory_action_controller',ROOT/'3_joint_trajectory_action_controller.py')
            path=ROOT/'candidate/servo_controller/servo_controller.py' if candidate else ROOT/'1_servo_controller.py'
            load('servo_controller.servo_controller',path)
            self.cm=load('servo_controller.controller_manager',ROOT/'2_controller_manager.py')
            self.node=self.cm.ControllerManager('controller_manager')
        except BaseException:
            self.context.__exit__(*sys.exc_info());raise
    def close(self):self.context.__exit__(None,None,None)
    def cache(self):return {i:s.position for i,s in self.node.servo_manager.get_position().items()}
    def bus(self):return self.node.servo_manager.publishers[0].messages
    def publish_cycle(self):
        with patch.object(self.cm,'time',types.SimpleNamespace(sleep=lambda _:(_ for _ in ()).throw(EndPublishCycle()))):
            try:self.node.publish_joint_states()
            except EndPublishCycle:pass
        return self.node.servo_states_pub.messages[-1],self.node.joint_states_pub.messages[-1]


class IntegrationTests(unittest.TestCase):
    def setUp(self):self.h=Harness()
    def tearDown(self):self.h.close()
    def test_constructor_no_bus_commands_and_services_constructed(self):
        self.assertEqual(self.h.bus(),[])
        self.assertEqual(len(FakeThread.created),1)
        self.assertEqual(len(self.h.node.subscriptions),2)
        self.assertEqual(self.h.node.controllers['gripper_controller'].action_server.name,
                         'gripper_controller/follow_joint_trajectory')
        self.assertEqual(self.h.cache(),{'6':500,'5':500,'4':500,'3':500,'2':500,'1':700})
    def test_state_publish_id_order_and_zero_joint_angles(self):
        state,joints=self.h.publish_cycle()
        self.assertEqual([s.id for s in state.servo_state],[6,5,4,3,2,1])
        self.assertEqual([s.position for s in state.servo_state],[500]*5+[700])
        self.assertEqual(joints.position,[0.]*6)
        self.assertEqual(self.h.bus(),[])
    def test_legacy_constructor_bug_reproduced_through_full_modules(self):
        with_nested=Harness(candidate=False)
        try:
            self.assertEqual(with_nested.cache()['6'],700)
            self.assertEqual(with_nested.cache()['1'],500)
            self.assertEqual(with_nested.bus(),[])
        finally:with_nested.close()
    def test_pulse_targets_preserved_and_state_updates(self):
        target=[500,600,825,110,500,300]
        msg=Message(position=[Message(id=i,position=v) for i,v in zip((6,5,4,3,2,1),target)])
        self.h.node.servo_controller_callback(msg)
        self.assertEqual([s.position for s in self.h.bus()[-1].position],target)
        state,_=self.h.publish_cycle()
        self.assertEqual([s.position for s in state.servo_state],target)
    def test_pulse_clamp_and_unknown_id_behavior_unchanged(self):
        msg=Message(duration=.001,position=[Message(id=1,position=-5),Message(id=6,position=1002),Message(id=9,position=400)])
        self.h.node.servo_controller_callback(msg)
        self.assertEqual([(s.id,s.position) for s in self.h.bus()[-1].position],[(1,0),(6,1000)])
        self.assertEqual(self.h.bus()[-1].duration,.02)
    def test_radian_gripper_zero_maps_to_configured_700(self):
        msg=Message(position_unit='rad',position=[Message(id=1,position=0.)])
        self.h.node.servo_controller_callback(msg)
        self.assertEqual(self.h.cache()['1'],700)
    def test_degrees_joint1_matches_existing_conversion(self):
        msg=Message(position_unit='deg',position=[Message(id=6,position=24.)])
        self.h.node.servo_controller_callback(msg)
        self.assertEqual(self.h.cache()['6'],600)
    def test_existing_joint_controller_callback_typeerror_not_fixed(self):
        msg=Message(name=['r_joint'],position=[0.])
        with self.assertRaises(TypeError):self.h.node.joint_controller_callback(msg)
        self.assertEqual(self.h.bus(),[])
    def test_existing_trajectory_success_uses_time_not_hardware_verification(self):
        trajectory=types.SimpleNamespace(joint_names=['r_joint'],
            header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=0,nanosec=0)),
            points=[types.SimpleNamespace(positions=[0.],time_from_start=types.SimpleNamespace(sec=0,nanosec=10000000))])
        outcomes=[]
        goal=types.SimpleNamespace(request=types.SimpleNamespace(trajectory=trajectory),
             succeed=lambda:outcomes.append('succeed'),abort=lambda:outcomes.append('abort'),is_cancel_requested=False)
        controller=self.h.node.controllers['gripper_controller']
        controller.follow_trajectory_callback(goal)
        self.assertEqual(outcomes,['succeed'])
        self.assertEqual(self.h.cache()['1'],700)
        self.assertEqual(len(self.h.bus()),1)
        self.assertEqual(controller.feedback_msg.actual.positions,[0.])
    def test_kinematics_input_order_preserved_but_not_physical_home(self):
        state,_=self.h.publish_cycle()
        import ast
        tree=ast.parse(KIN.read_text());cls=next(n for n in tree.body if isinstance(n,ast.ClassDef))
        method=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='get_servo_position')
        # Use simple list stand-in for NumPy array; inspect exact upstream filtering/order.
        env={'np':types.SimpleNamespace(array=list)}
        exec(compile(ast.Module(body=[method],type_ignores=[]),str(KIN),'exec'),env)
        obj=types.SimpleNamespace();env['get_servo_position'](obj,state)
        self.assertEqual(obj.current_servo_positions,[500]*5)
        self.assertNotEqual(obj.current_servo_positions,[500,600,825,110,500])


if __name__=='__main__':
    suite=unittest.defaultTestLoader.loadTestsFromTestCase(IntegrationTests)
    result=unittest.TextTestRunner(verbosity=2).run(suite)
    paths=[ROOT/'2_controller_manager.py',ROOT/'3_joint_trajectory_action_controller.py',
           ROOT/'candidate/servo_controller/servo_controller.py',ROOT/'5_servo_controller.yaml',JOINT,KIN]
    record={'schema':'servo-cache-constructor-integration-fake-ros-v1',
        'tests_run':result.testsRun,'passed':result.wasSuccessful(),
        'scope':'Full archived module imports and controller constructors/callbacks; fake ROS transport/messages/clock/thread only',
        'real_ros_launch_verified':False,'real_dds_verified':False,'real_message_types_verified':False,
        'serial_opened':False,'robot_contacted':False,'candidate_deployed':False,
        'existing_out_of_scope_findings':['joint_controller callback passes scalar as position list: TypeError',
            'trajectory succeed is elapsed-time completion, not independent hardware arrival'],
        'sources':[{'path':str(p),'sha256':hashlib.sha256(p.read_bytes()).hexdigest()} for p in paths]}
    (ROOT/'isolated_constructor_tests.json').write_text(json.dumps(record,indent=2)+'\n')
    if not result.wasSuccessful():raise SystemExit(1)
