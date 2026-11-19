#!/usr/bin/env python3
"""Offline AST regressions for captured runtime servo-state semantics.

Never import or instantiate robot nodes; parse hashed local source snapshots.
"""
import ast
import hashlib
import json
from pathlib import Path
import unittest

ROOT=Path(__file__).resolve().parent.parent/'data/servo_feedback_source_audit_v1'


def method(filename,cls,name):
    tree=ast.parse((ROOT/filename).read_text())
    node=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name==cls)
    return next(n for n in node.body if isinstance(n,(ast.FunctionDef,ast.AsyncFunctionDef)) and n.name==name)


class FeedbackSemanticsTests(unittest.TestCase):
    def test_snapshot_hashes_and_source_install_agree(self):
        manifest=json.loads((ROOT/'manifest.json').read_text())
        for name,entry in manifest.items():
            self.assertEqual(hashlib.sha256((ROOT/name).read_bytes()).hexdigest(),entry['sha256'])
        self.assertEqual(manifest['controller_manager_source.py']['sha256'],manifest['controller_manager_install.py']['sha256'])
        self.assertEqual(manifest['servo_controller_source.py']['sha256'],manifest['servo_manager_runtime.py']['sha256'])

    def test_setter_writes_target_cache_before_publish(self):
        node=method('servo_manager_runtime.py','ServoManager','set_position')
        source=ast.unparse(node)
        self.assertIn("self.servos[str(i.id)].position = position",source)
        self.assertLess(source.index('self.servos'),source.index('self.servo_position_pub.publish'))
        self.assertNotIn('bus_servo_read_position',source)

    def test_getter_returns_cache_without_hardware_read(self):
        node=method('servo_manager_runtime.py','ServoManager','get_position')
        self.assertEqual(len(node.body),1)
        self.assertEqual(ast.unparse(node.body[0]),'return self.servos')

    def test_publisher_and_fk_consume_same_cache_topic(self):
        publisher=ast.unparse(method('controller_manager_install.py','ControllerManager','publish_joint_states'))
        fk=ast.unparse(method('kinematics_runtime.py','SearchKinematicsSolutionsNode','get_current_pose_srv'))
        callback=ast.unparse(method('kinematics_runtime.py','SearchKinematicsSolutionsNode','get_servo_position'))
        self.assertIn('self.servo_manager.get_position()',publisher)
        self.assertIn('positions[i].position',publisher)
        self.assertNotIn('bus_servo_read_position',publisher)
        self.assertIn('transform.pulse2angle(self.current_servo_positions)',fk)
        self.assertIn('servo_states.append(i.position)',callback)

    def test_hardware_reader_has_blocking_queue_and_no_id_command_validation(self):
        node=method('hardware_sdk_runtime.py','Board','bus_servo_read_and_unpack')
        src=ast.unparse(node)
        self.assertIn('self.bus_servo_queue.get(block=True)',src)
        self.assertNotIn('timeout=',src)
        self.assertIn('servo_id, cmd, success',src)
        self.assertNotIn('cmd ==',src)
        self.assertNotIn('servo_id ==',src)


if __name__=='__main__':unittest.main()
