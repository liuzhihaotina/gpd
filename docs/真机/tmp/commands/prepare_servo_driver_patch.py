#!/usr/bin/env python3
"""Build opt-in driver patch from audited snapshots. Local files only.

Does not contact, upload, import a live SDK, open serial or restart any node.
"""
import argparse
import ast
import difflib
import hashlib
import json
from pathlib import Path

HERE=Path(__file__).resolve().parent
SNAPSHOT=HERE.parent/'data/servo_feedback_source_audit_v1'


def replace_once(text,old,new):
    if text.count(old)!=1:
        raise ValueError('source anchor not unique: '+old[:100])
    return text.replace(old,new,1)


def prepare(output):
    if output.exists():raise ValueError('refuse overwrite')
    manifest=json.loads((SNAPSHOT/'manifest.json').read_text())
    names={'hardware_sdk_runtime.py':'ros_robot_controller_sdk.py',
           'hardware_node_runtime.py':'ros_robot_controller_node.py'}
    originals={};raw_base_hashes={}
    for source,target in names.items():
        content=(SNAPSHOT/source).read_bytes()
        if hashlib.sha256(content).hexdigest()!=manifest[source]['sha256']:
            raise ValueError('snapshot changed: '+source)
        raw_base_hashes[target]=hashlib.sha256(content).hexdigest()
        originals[target]=content.decode().replace('\r\n','\n')
    sdk=originals['ros_robot_controller_sdk.py']
    sdk=replace_once(sdk,'def __init__(self, device="/dev/rrc", baudrate=1000000, timeout=5):',
        'def __init__(self, device="/dev/rrc", baudrate=1000000, timeout=5, *, diagnostic_readback=False):')
    sdk=replace_once(sdk,'        self.enable_recv = False\n',
        '        self.enable_recv = False\n        self._diagnostic_readback = None\n')
    sdk=replace_once(sdk,'        time.sleep(0.5)\n        threading.Thread(target=self.recv_task, daemon=True).start()',
        '''        if diagnostic_readback:
            from .driver_owned_servo_readback import DriverOwnedServoReadback
            self._diagnostic_readback = DriverOwnedServoReadback(self)
        time.sleep(0.5)
        threading.Thread(target=self.recv_task, daemon=True).start()''')
    sdk=replace_once(sdk,'    def packet_report_serial_servo(self, data):\n        try:',
        '''    def packet_report_serial_servo(self, data):
        if self._diagnostic_readback is not None:
            self._diagnostic_readback.on_payload(data)
            return
        try:''')
    sdk=replace_once(sdk,'        self.port.write(buf)\n',
        '''        if self._diagnostic_readback is not None:
            if int(func) == int(PacketFunction.PACKET_FUNC_BUS_SERVO):
                raise RuntimeError('static diagnostic mode: BUS_SERVO writes and legacy queries disabled')
            self._diagnostic_readback.write_frame(bytes(buf), time.monotonic()+0.2)
        else:
            self.port.write(buf)
''')
    sdk=replace_once(sdk,'    def bus_servo_read_and_unpack(self, servo_id, cmd, unpack):\n',
        '''    def bus_servo_read_diagnostic(self, servo_id, command, timeout_s=0.3):
        if self._diagnostic_readback is None:
            raise RuntimeError('diagnostic readback disabled')
        return self._diagnostic_readback.read(servo_id, command, timeout_s=timeout_s)

    def bus_servo_read_and_unpack(self, servo_id, cmd, unpack):
        # Opt-in mode has one queue owner; never let old readers consume it.
        if self._diagnostic_readback is not None:
            return None
''')
    sdk=replace_once(sdk,'    def read_torque_state(self, servo_id, retries=3, timeout=0.3):\n',
        '''    def read_torque_state(self, servo_id, retries=3, timeout=0.3):
        if getattr(self.board, '_diagnostic_readback', None) is not None:
            return None
''')
    sdk=replace_once(sdk,'    def bus_servo_read_torque_state(self, servo_id):\n',
        '''    def bus_servo_read_torque_state(self, servo_id):
        if self._diagnostic_readback is not None:
            return None
''')
    node=originals['ros_robot_controller_node.py']
    node=replace_once(node,'import math\n','import math\nimport json\nfrom rcl_interfaces.msg import ParameterDescriptor\n')
    node=replace_once(node,'        self.board = Board()\n',
        '''        readonly = ParameterDescriptor(read_only=True)
        self.declare_parameter('diagnostic_readback', False, readonly)
        self.declare_parameter('diagnostic_servo_id', 6, readonly)
        enabled = self.get_parameter('diagnostic_readback').value
        servo_id = self.get_parameter('diagnostic_servo_id').value
        if type(enabled) is not bool or type(servo_id) is not int or not 1 <= servo_id <= 6:
            raise ValueError('invalid diagnostic startup parameters')
        self.diagnostic_servo_id = servo_id
        self.board = Board(diagnostic_readback=enabled)
''')
    node=replace_once(node,"        self.create_service(Trigger, '~/init_finish', self.get_node_state)\n",
        '''        self.create_service(Trigger, '~/init_finish', self.get_node_state)
        if enabled:
            self.create_service(Trigger, '~/bus_servo/read_position_diagnostic', self.read_position_diagnostic, callback_group=timer_cb_group)
            self.create_service(Trigger, '~/bus_servo/read_offset_diagnostic', self.read_offset_diagnostic, callback_group=timer_cb_group)
''')
    node=replace_once(node,'    def get_bus_servo_state(self, request, response):\n',
        '''    def _diagnostic_read(self, command, response):
        try:
            result = self.board.bus_servo_read_diagnostic(self.diagnostic_servo_id, command, timeout_s=0.3)
            response.success = result.status == 'matching_reply_received'
            response.message = json.dumps({**result.to_dict(),
                'source': 'driver_bus_read_reply_not_target_cache',
                'position_is_calibrated_joint_angle': False,
                'physical_arrival_verified': False})
        except Exception as exc:
            response.success = False
            response.message = json.dumps({'status': 'diagnostic_exception', 'value': None,
                'error': str(exc), 'target_cache_used': False})
        return response

    def read_position_diagnostic(self, request, response):
        return self._diagnostic_read(0x05, response)

    def read_offset_diagnostic(self, request, response):
        return self._diagnostic_read(0x22, response)

    def get_bus_servo_state(self, request, response):
        if self.board._diagnostic_readback is not None:
            # Old service cannot express timed/correlated diagnostic semantics.
            response.success = False
            response.state = []
            return response
''')
    output.mkdir(parents=True)
    package=output/'candidate/ros_robot_controller';package.mkdir(parents=True)
    (package/'__init__.py').write_text('')
    candidates={'ros_robot_controller_sdk.py':sdk,'ros_robot_controller_node.py':node,
        'bounded_servo_readonly.py':(HERE/'bounded_servo_readonly.py').read_text(),
        'driver_owned_servo_readback.py':(HERE/'driver_owned_servo_readback.py').read_text().replace(
            'from bounded_servo_readonly import','from .bounded_servo_readonly import')}
    changes=[];file_info={}
    for name,text in candidates.items():
        ast.parse(text)
        (package/name).write_text(text)
        old=originals.get(name,'')
        changes.extend(difflib.unified_diff(old.splitlines(True),text.splitlines(True),
            fromfile='a/ros_robot_controller/'+name,tofile='b/ros_robot_controller/'+name))
        file_info[name]={'candidate_sha256':hashlib.sha256(text.encode()).hexdigest(),
            'base_sha256':raw_base_hashes.get(name),
            'normalized_base_sha256':hashlib.sha256(old.encode()).hexdigest() if old else None}
    (output/'driver.patch').write_text(''.join(changes))
    result={'schema':'servo-driver-local-patch-bundle-v1','source_snapshot':str(SNAPSHOT),
        'files':file_info,'diagnostic_mode_default':False,
        'runtime_modified':False,'robot_connected':False,'motion_sent':False,
        'services_when_opted_in':['~/bus_servo/read_position_diagnostic','~/bus_servo/read_offset_diagnostic'],
        'legacy_bus_reads_when_opted_in':'disabled, return unavailable; no hidden queue sharing',
        'command_cache_topics_changed':False,
        'static_mode_bus_writes':'blocked at Board.buf_write; new whitelisted read path bypasses only this command dispatch',
        'write_failure_behavior':'latch serial writes unavailable; no automatic retry or recovery',
        'deployment_allowed':False,
        'whole_node_restart_is_readonly':False,
        'startup_side_effects_preserved':['PWM servo 1 offset write to 0',
            'motor speed commands 1..4 to 0','serial open/reset lines and receive thread'],
        'patch_line_endings':'LF normalized; raw baseline hash and normalized baseline hash recorded separately'}
    (output/'manifest.json').write_text(json.dumps(result,indent=2)+'\n')
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output-dir',required=True,type=Path)
    a=p.parse_args();prepare(a.output_dir);print('Local candidate:',a.output_dir)
