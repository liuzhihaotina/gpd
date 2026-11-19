#!/usr/bin/env python3
"""Local v4 single-ID read service candidate. Never deploys or connects to robot."""
import argparse
import ast
import difflib
import hashlib
import json
from pathlib import Path
import tempfile
from prepare_servo_driver_patch import prepare, replace_once, HERE, SNAPSHOT


def prepare_v4(output):
    if output.exists(): raise ValueError('refuse overwrite')
    with tempfile.TemporaryDirectory() as directory:
        v3 = Path(directory)/'v3'
        manifest = prepare(v3)
        files = {name: (v3/'candidate/ros_robot_controller'/name).read_text()
                 for name in manifest['files']}
    node = files['ros_robot_controller_node.py']
    node = replace_once(node, 'from std_msgs.msg import UInt16, Bool',
                        'from std_msgs.msg import UInt16, Bool, String')
    node = replace_once(node, '        if enabled:\n            self.create_service(Trigger,',
        """        if enabled:
            self.diagnostic_result_pub = self.create_publisher(String, '~/bus_servo/diagnostic_read_result', 10)
            self.create_service(GetBusServoState, '~/bus_servo/read_one_diagnostic', self.read_one_diagnostic, callback_group=timer_cb_group)
            self.create_service(Trigger,""")
    node = replace_once(node, '    def get_bus_servo_state(self, request, response):\n',
        """    def read_one_diagnostic(self, request, response):
        from .servo_read_one_request import validate_one_request, valid_read_result
        response.success = False
        response.state = []
        detail = {'schema': 'servo-single-diagnostic-result-v1',
            'source': 'driver_bus_read_reply_not_target_cache',
            'value': None, 'hardware_query_attempted': False,
            'target_cache_used': False, 'physical_arrival_verified': False,
            'automatic_retry_allowed': False}
        try:
            sid, command = validate_one_request(request.cmd)
        except (ValueError, AttributeError, TypeError) as exc:
            detail.update(status='invalid_request_no_send', error=str(exc))
        else:
            detail.update(servo_id=sid, command=command)
            try:
                detail['hardware_query_attempted'] = True
                result = self.board.bus_servo_read_diagnostic(sid, command, timeout_s=0.3)
                detail.update(result.to_dict())
                if valid_read_result(result, sid, command):
                    state = BusServoState()
                    state.present_id = [sid]
                    if command == 0x05:
                        state.position = [result.value]
                    else:
                        state.offset = [result.value]
                    response.state = [state]
                    response.success = True
                else:
                    detail['value'] = None
                    detail['status'] = 'no_valid_result'
                    detail['upstream_status'] = result.status
            except Exception as exc:
                detail.update(status='diagnostic_exception', value=None, error=str(exc))
        # This topic carries provenance omitted by the existing typed service.
        # It is diagnostic logging, not a measured joint-state replacement.
        detail['service_success'] = response.success
        detail['recorded_monotonic'] = time.monotonic()
        message = String()
        message.data = json.dumps(detail, allow_nan=False)
        self.diagnostic_result_pub.publish(message)
        return response

    def get_bus_servo_state(self, request, response):
""")
    files['ros_robot_controller_node.py'] = node
    files['servo_read_one_request.py'] = (HERE/'servo_read_one_request.py').read_text().replace(
        'from bounded_servo_readonly import', 'from .bounded_servo_readonly import')
    output.mkdir(parents=True)
    package = output/'candidate/ros_robot_controller'; package.mkdir(parents=True)
    (package/'__init__.py').write_text('')
    raw_sources = {'ros_robot_controller_sdk.py': 'hardware_sdk_runtime.py',
                   'ros_robot_controller_node.py': 'hardware_node_runtime.py'}
    changes=[]; info={}
    for name, text in files.items():
        ast.parse(text); (package/name).write_text(text)
        old = (SNAPSHOT/raw_sources[name]).read_bytes() if name in raw_sources else b''
        normalized = old.decode().replace('\r\n', '\n')
        changes.extend(difflib.unified_diff(normalized.splitlines(True), text.splitlines(True),
            fromfile='a/ros_robot_controller/'+name, tofile='b/ros_robot_controller/'+name))
        info[name] = {'candidate_sha256':hashlib.sha256(text.encode()).hexdigest(),
            'base_sha256':hashlib.sha256(old).hexdigest() if old else None,
            'normalized_base_sha256':hashlib.sha256(normalized.encode()).hexdigest() if old else None}
    (output/'driver.patch').write_text(''.join(changes))
    manifest.update(schema='servo-driver-local-v4-single-id-bundle', files=info,
        new_service='~/bus_servo/read_one_diagnostic (GetBusServoState)',
        provenance_topic='~/bus_servo/diagnostic_read_result (String JSON)',
        scope='one ID1..6; exactly one position/offset flag per request; no loop/batch',
        v3_trigger_services_preserved=True, diagnostic_servo_id_parameter_still_readonly=True,
        runtime_modified=False, robot_connected=False, deployment_allowed=False)
    (output/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    return manifest


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output-dir', type=Path, required=True)
    a=p.parse_args(); prepare_v4(a.output_dir); print('Local v4 candidate:',a.output_dir)
