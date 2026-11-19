#!/usr/bin/env python3
"""Offline source audit: reproduce vendor cache order using fake ROS objects.

Executes only archived ServoState/ServoManager class definitions. No ROS import,
serial open, network connection or installed module modification.
"""
import ast
import hashlib
import json
from pathlib import Path
import unittest

ROOT=Path('/ws/docs/真机/tmp/data/gripper_startup_source_audit_20261022')
SOURCE=ROOT/'1_servo_controller.py'
PARAMS={'joint1.init':500,'joint2.init':500,'joint3.init':500,
        'joint4.init':500,'joint5.init':500,'r_joint.init':700}
CONNECTED={'6':'joint1','5':'joint2','4':'joint3','3':'joint4','2':'joint5','1':'r_joint'}


class Publisher:
    def __init__(self): self.messages=[]
    def publish(self,msg): self.messages.append(msg)


class Message:
    def __init__(self): self.position=[]


class FakeNode:
    def __init__(self,*args,**kwargs):
        self.publishers=[]
    def get_parameter(self,key):
        return type('Parameter',(),{'value':PARAMS[key]})()
    def create_publisher(self,*args):
        p=Publisher();self.publishers.append(p);return p
    def create_client(self,*args,**kwargs):
        return type('Client',(),{'wait_for_service':lambda self:True})()
    def get_logger(self):
        return type('Logger',(),{'info':lambda *args:None})()


def manager(connected=None, source=SOURCE):
    tree=ast.parse(source.read_text())
    classes=[n for n in tree.body if isinstance(n,ast.ClassDef)
             and n.name in ('ServoState','ServoManager')]
    assert len(classes)==2
    env={'Node':FakeNode,'ReentrantCallbackGroup':object,
         'ServosPosition':Message,'ServoPosition':Message,'GetBusServoState':object}
    exec(compile(ast.Module(body=classes,type_ignores=[]),str(source),'exec'),env)
    return env['ServoManager'](CONNECTED if connected is None else connected)


class AuditTests(unittest.TestCase):
    def test_current_order_initial_cache(self):
        m=manager()
        self.assertEqual({i:s.position for i,s in m.servos.items()},
                         {'6':700,'5':500,'4':500,'3':500,'2':500,'1':500})
    def test_no_startup_position_publish(self):
        self.assertEqual(manager().publishers[0].messages,[])
    def test_id_sorted_order_changes_initial_cache(self):
        m=manager(dict(reversed(list(CONNECTED.items()))))
        self.assertEqual({i:s.position for i,s in m.servos.items()},
                         {'1':700,'2':500,'3':500,'4':500,'5':500,'6':500})
    def test_300_appears_after_set_position(self):
        m=manager();cmd=Message();cmd.id=1;cmd.position=300
        m.set_position(1.,[cmd])
        self.assertEqual(m.get_position()['1'].position,300)
        self.assertEqual(len(m.publishers[0].messages),1)
    def test_cache_updates_even_publish_raises(self):
        m=manager();cmd=Message();cmd.id=1;cmd.position=300
        def fail(msg):raise RuntimeError('fake middleware failure')
        m.publishers[0].publish=fail
        with self.assertRaises(RuntimeError):m.set_position(1.,[cmd])
        self.assertEqual(m.get_position()['1'].position,300)


CANDIDATE=ROOT/'candidate/servo_controller/servo_controller.py'


class CandidateTests(unittest.TestCase):
    def test_all_permutations_bind_each_name_to_its_id(self):
        import itertools
        for order in itertools.permutations(CONNECTED.items()):
            m=manager(dict(order),CANDIDATE)
            self.assertEqual({i:s.position for i,s in m.servos.items()},
                             {i:PARAMS[name+'.init'] for i,name in CONNECTED.items()})
            self.assertEqual(list(m.servos),[i for i,name in order])
            self.assertEqual(m.publishers[0].messages,[])
    def test_sparse_ids_keep_named_parameters(self):
        m=manager({'6':'joint1','1':'r_joint'},CANDIDATE)
        self.assertEqual({i:s.position for i,s in m.servos.items()},{'6':500,'1':700})
    def test_missing_parameter_fails_before_publisher(self):
        saved=PARAMS['r_joint.init']
        try:
            PARAMS['r_joint.init']=None
            with self.assertRaisesRegex(ValueError,'r_joint'):
                manager(source=CANDIDATE)
        finally:PARAMS['r_joint.init']=saved
    def test_target_update_path_preserved(self):
        m=manager(source=CANDIDATE);cmd=Message();cmd.id=1;cmd.position=300
        m.set_position(1.,[cmd])
        self.assertEqual(m.get_position()['1'].position,300)
        self.assertEqual(m.publishers[0].messages[0].position[0].id,1)
        self.assertEqual(m.publishers[0].messages[0].position[0].position,300)


if __name__=='__main__':
    suite=unittest.TestSuite([
        unittest.defaultTestLoader.loadTestsFromTestCase(AuditTests),
        unittest.defaultTestLoader.loadTestsFromTestCase(CandidateTests)])
    result=unittest.TextTestRunner(verbosity=2).run(suite)
    data={'schema':'gripper-startup-cache-offline-audit-v1','tests_run':result.testsRun,
          'passed':result.wasSuccessful(),'robot_modified':False,'hardware_queries':0,
          'candidate_sha256':hashlib.sha256(CANDIDATE.read_bytes()).hexdigest(),
          'candidate_path':str(CANDIDATE),'candidate_deployed':False,
          'candidate_permutations_checked':720,
          'source_sha256':hashlib.sha256(SOURCE.read_bytes()).hexdigest(),
          'source':str(SOURCE),'connected_ids_insertion_order':list(CONNECTED.items()),
          'configured_named_init':PARAMS,
          'reproduced_initial_cache':{i:s.position for i,s in manager().servos.items()},
          'cache_300_last_publisher_identified':False,
          'firmware_offset_position_formula_identified':False,
          'physical_cause_of_id1_235_identified':False}
    (ROOT/'offline_cache_tests.json').write_text(json.dumps(data,indent=2)+'\n')
    if not result.wasSuccessful():raise SystemExit(1)
