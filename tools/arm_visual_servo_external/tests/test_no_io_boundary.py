import ast
from pathlib import Path
import unittest

ROOT=Path(__file__).resolve().parents[1] / 'src' / 'arm_visual_servo_external'
NO_IO_MODULES=('runtime/runtime_guard.py','runtime/supervised_handover.py',
               'authorization/static_trial_contract.py')
FORBIDDEN_IMPORTS={'serial','subprocess','signal','rclpy','rospy','paramiko','asyncssh'}

class NoIOModuleAudit(unittest.TestCase):
    def test_no_forbidden_imports_or_process_device_api_calls(self):
        for name in NO_IO_MODULES:
            tree=ast.parse((ROOT/name).read_text(),filename=name)
            for node in ast.walk(tree):
                if isinstance(node,ast.Import):
                    for alias in node.names:
                        self.assertNotIn(alias.name.split('.')[0],FORBIDDEN_IMPORTS,(name,alias.name))
                if isinstance(node,ast.ImportFrom) and node.module:
                    self.assertNotIn(node.module.split('.')[0],FORBIDDEN_IMPORTS,(name,node.module))
                if isinstance(node,ast.Call):
                    func=node.func
                    ident=(func.id if isinstance(func,ast.Name) else
                           func.attr if isinstance(func,ast.Attribute) else '')
                    self.assertNotIn(ident,{'Popen','run','call','check_call','check_output',
                                            'kill','killpg','system','popen','open'},(name,ident))

if __name__=='__main__': unittest.main(verbosity=2)
