#!/usr/bin/env python3
"""LOCAL ROS integration, fake bus ONLY. Two real ROS processes, no robot I/O.

Dedicated domain187 and localhost; synthetic observations and fake bus reads.
Does not expose live services or import serial/SDK. No hardware fallback.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

DOMAIN = '187'
NS = '/external_servo_fake_integration'
SCENARIOS = ('improve', 'lost_target', 'worsen', 'read_timeout')


def guard():
    if os.environ.get('ROS_DOMAIN_ID') != DOMAIN or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('requires dedicated domain187, localhost only')
    def audit(event, args):
        if event == 'import' and (args[0] == 'serial' or 'ros_robot_controller_sdk' in args[0]):
            raise RuntimeError('hardware imports forbidden')
        if event == 'open' and isinstance(args[0], (str, bytes)):
            path = os.fsdecode(args[0])
            if path.startswith('/dev/') and path != '/dev/null':
                raise RuntimeError('device access forbidden: ' + path)
    sys.addaudithook(audit)


def server(root):
    guard()
    signal.alarm(60)
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from arm_visual_servo_external.tools.simulation.simulate_session import run_simulation
    rclpy.init()
    node = Node('fake_bus_server', namespace=NS)
    publisher = node.create_publisher(String, NS+'/synthetic_result', 10)
    event_publisher = node.create_publisher(String, NS+'/synthetic_events', 100)
    results = {}
    services = []
    def handler(scenario):
        def callback(request, response):
            # Trigger services intentionally limited to named, fixed scenarios.
            replay = scenario in results
            if not replay:
                results[scenario] = run_simulation(root/scenario, scenario=scenario)
                for entry in results[scenario]['journal_inspection']['records']:
                    if entry['event'] not in ('hardware_snapshot','synthetic_visual_proposal',
                            'motion_intent_durable','motion_write_returned',
                            'internal_arrival_confirmed','synthetic_visual_assessment','simulation_fault'):
                        continue
                    event = String()
                    event.data = json.dumps({'scenario':scenario, 'synthetic':True,
                        'hardware_io':False, 'source':'fake_bus_and_synthetic_observation',
                        'journal_sequence':entry['sequence'], 'event':entry['event'],
                        'data':entry['data']})
                    event_publisher.publish(event)
            result = results[scenario]
            summary = {k:v for k,v in result.items() if k != 'journal_inspection'}
            summary.update(synthetic=True, hardware_io=False, replay_without_execution=replay)
            msg = String(); msg.data = json.dumps(summary); publisher.publish(msg)
            response.success = True  # RPC completed, NOT servo arrival/grasp success.
            response.message = msg.data
            return response
        return callback
    for scenario in SCENARIOS:
        services.append(node.create_service(Trigger, NS+'/scenario/'+scenario, handler(scenario)))
    print('FAKE_SERVER_READY', flush=True)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node(); rclpy.shutdown()


def client(root):
    guard()
    def deadline(signum, frame): raise TimeoutError('isolated test deadline')
    signal.signal(signal.SIGALRM, deadline); signal.alarm(50)
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    root.mkdir(exist_ok=False)
    report = {'schema':'external-servo-real-ROS-fake-bus-v1', 'passed':False,
              'robot_contacted':False, 'serial_opened':False, 'scenarios':[],
              'real_image_used':False, 'real_rclpy_DDS':True,
              'namespace':NS, 'domain':int(DOMAIN), 'child_cleaned':False}
    rclpy.init(); node = Node('test_client', namespace=NS); messages=[];events=[]
    event_sub = node.create_subscription(String, NS+'/synthetic_events',
                                         lambda m: events.append(json.loads(m.data)), 100)
    sub = node.create_subscription(String, NS+'/synthetic_result',
                                   lambda m: messages.append(json.loads(m.data)), 10)
    proc = None
    log = (root/'server.log').open('wb')
    try:
        proc = subprocess.Popen([sys.executable, str(Path(__file__).resolve()),
                                 '--server', '--output-dir', str(root)],
                                env=os.environ.copy(), stdout=log, stderr=subprocess.STDOUT,
                                start_new_session=True)
        report['server_pid'] = proc.pid
        clients = {s:node.create_client(Trigger, NS+'/scenario/'+s) for s in SCENARIOS}
        for c in clients.values():
            if not c.wait_for_service(timeout_sec=5): raise RuntimeError('fake scenario service unavailable')
        # Allow publisher/subscriber discovery before first result.
        end = time.monotonic()+1
        while time.monotonic()<end: rclpy.spin_once(node, timeout_sec=.05)
        for scenario in SCENARIOS + ('improve',):
            previous=len(messages)
            future=clients[scenario].call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=5)
            if not future.done() or future.result() is None or not future.result().success:
                raise RuntimeError('RPC failed; no automatic retry')
            result=json.loads(future.result().message)
            end=time.monotonic()+3
            while len(messages)==previous and time.monotonic()<end:
                rclpy.spin_once(node,timeout_sec=.05)
            if len(messages)!=previous+1 or messages[-1]!=result:
                raise RuntimeError('topic/service result mismatch')
            if result['fake_motion_count']!=1 or result['robot_contacted'] or result['automatic_grasp_allowed']:
                raise RuntimeError('fake scenario invariant violated')
            if scenario=='read_timeout':
                if result['status']!='fault_stopped':raise RuntimeError('timeout not faulted')
            elif scenario!='improve':
                if result['assessment']['improved'] or result['assessment']['automatic_return_allowed']:
                    raise RuntimeError('failure did not hold')
            if len(report['scenarios'])==4:
                if not result['replay_without_execution']:raise RuntimeError('duplicate executed')
            elif result['replay_without_execution']:raise RuntimeError('unexpected duplicate')
            report['scenarios'].append(result)
        # Separate topics have no total order. Wait for the expected per-scenario
        # terminal journal event, then inspect each ordered event stream.
        end=time.monotonic()+4
        def terminal_events_present():
            return all(any(e['scenario']==s and e['event']==
                ('simulation_fault' if s=='read_timeout' else 'synthetic_visual_assessment')
                for e in events) for s in SCENARIOS)
        while not terminal_events_present() and time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.05)
        if not terminal_events_present():raise RuntimeError('missing typed-stage event stream')
        for scenario in SCENARIOS:
            stream=[e for e in events if e['scenario']==scenario]
            sequences=[e['journal_sequence'] for e in stream]
            if sequences!=sorted(set(sequences)):raise RuntimeError('duplicate/out-of-order journal event')
            if any(e['synthetic'] is not True or e['hardware_io'] is not False for e in stream):
                raise RuntimeError('synthetic source label missing')
            types=[e['event'] for e in stream]
            if types.count('motion_intent_durable')!=1 or types.count('motion_write_returned')!=1:
                raise RuntimeError('repeated or missing command event')
            if scenario!='read_timeout':
                if types.count('hardware_snapshot')!=3 or 'internal_arrival_confirmed' not in types:
                    raise RuntimeError('measurement/arrival stream incomplete')
            elif types.count('hardware_snapshot')!=1 or 'internal_arrival_confirmed' in types:
                raise RuntimeError('read failure fabricated a measurement')
        report['stage_events']=events
        report['stage_event_checks_passed']=True
        graph=set(node.get_node_names_and_namespaces())
        expected={('test_client',NS),('fake_bus_server',NS)}
        if graph!=expected:raise RuntimeError('test domain not isolated: '+repr(graph))
        topics={name for name, types in node.get_topic_names_and_types()}
        forbidden={'/servo_controller','/joint_states','/controller_manager/joint_states',
                   '/ros_robot_controller/bus_servo/set_position'}
        if topics & forbidden:raise RuntimeError('production topic leaked')
        report.update(passed=True, graph=sorted(graph), topics=sorted(topics),
                      duplicate_request_did_not_execute=True)
    except BaseException as exc:
        report['error']=repr(exc)
        raise
    finally:
        if proc is not None:
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGTERM)
                try:proc.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGKILL);proc.wait(timeout=3)
            report['child_cleaned']=proc.poll() is not None
        log.close();node.destroy_node();rclpy.shutdown()
        (root/'ros_integration_result.json').write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps({k:v for k,v in report.items() if k not in ('scenarios','stage_events')},indent=2),flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--server',action='store_true')
    args=parser.parse_args()
    if args.server:server(args.output_dir)
    else:client(args.output_dir)
