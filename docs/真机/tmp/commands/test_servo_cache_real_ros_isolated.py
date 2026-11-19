#!/usr/bin/env python3
"""Real rclpy/DDS test in domain173; production modules unchanged.

Temporary candidate loaded under its canonical import name in child only.
All bus output remapped into a test sink; no hardware node is started.
"""
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parent
NS='/cache_iso_20261022_050428'
DOMAIN='173'


def guard():
    if os.environ.get('ROS_DOMAIN_ID')!=DOMAIN or os.environ.get('ROS_LOCALHOST_ONLY')!='1':
        raise RuntimeError('wrong isolation environment')
    def audit(event,args):
        if event=='open':
            name=args[0]
            if isinstance(name,(str,bytes)):
                name=os.fsdecode(name)
                if name.startswith('/dev/') and name!='/dev/null':
                    raise RuntimeError('test forbids device access: '+name)
        if event=='import' and (args[0]=='serial' or 'ros_robot_controller_sdk' in args[0]):
            raise RuntimeError('hardware module forbidden')
    sys.addaudithook(audit)


def child():
    guard()
    signal.alarm(80)  # Independent child expiry even if SSH/parent disappears.
    candidate=ROOT/'candidate_servo_controller.py'
    expected=json.loads((ROOT/'config.json').read_text())['candidate_sha256']
    if hashlib.sha256(candidate.read_bytes()).hexdigest()!=expected:raise RuntimeError('candidate mismatch')
    import servo_controller
    spec=importlib.util.spec_from_file_location('servo_controller.servo_controller',candidate)
    module=importlib.util.module_from_spec(spec)
    sys.modules[spec.name]=module;spec.loader.exec_module(module)
    from servo_controller.controller_manager import ControllerManager
    from rclpy.executors import MultiThreadedExecutor
    node=ControllerManager('controller_manager')
    assert str(sys.modules['servo_controller.servo_controller'].__file__)==str(candidate)
    assert node.get_namespace()==NS and node.servo_manager.get_namespace()==NS
    assert node.servo_manager.servo_position_pub.topic_name==NS+'/sink/commands'
    print('__CHILD_READY__'+json.dumps({'pid':os.getpid(),'namespace':node.get_namespace(),
        'candidate':str(candidate),'sink_topic':node.servo_manager.servo_position_pub.topic_name}),flush=True)
    executor=MultiThreadedExecutor();executor.add_node(node);executor.spin()


def parent():
    guard()
    def deadline(signum,frame):raise TimeoutError('bounded isolated test deadline')
    signal.signal(signal.SIGALRM,deadline);signal.alarm(90)
    import rclpy
    from rclpy.node import Node
    from std_srvs.srv import Trigger
    from servo_controller_msgs.msg import ServoStateList,ServosPosition as Input,ServoPosition as InputPos
    from ros_robot_controller_msgs.msg import ServosPosition as Output
    from ros_robot_controller_msgs.srv import GetBusServoState
    from sensor_msgs.msg import JointState
    output=ROOT/'result.json'
    if output.exists():raise RuntimeError('test already recorded; refuse repeat')
    record={'schema':'servo-cache-real-ros-domain-isolated-v1','domain':173,'namespace':NS,
        'hardware_node_started':False,'hardware_queries':0,'production_modules_modified':False,
        'candidate_deployed':False,'real_rclpy':True,'real_generated_messages':True,
        'checks':[],'child_pid':None,'child_terminated':False}
    def save():
        tmp=output.with_suffix('.tmp');tmp.write_text(json.dumps(record,indent=2)+'\n');os.replace(tmp,output)
    save();rclpy.init();node=Node('test_sink',namespace=NS)
    bus=[];states=[];joints=[];calls=[];process=None;log=None
    def dummy_state(req,res):
        calls.append('unexpected_get_state');res.success=False;return res
    def dummy_init(req,res):
        calls.append('unexpected_init_request');res.success=True;return res
    services=[node.create_service(GetBusServoState,NS+'/stub/get_state',dummy_state),
              node.create_service(Trigger,NS+'/stub/init_finish',dummy_init)]
    subscriptions=[node.create_subscription(Output,NS+'/sink/commands',lambda m:bus.append(m),10),
        node.create_subscription(ServoStateList,NS+'/controller_manager/servo_states',lambda m:states.append(m),10),
        node.create_subscription(JointState,NS+'/controller_manager/joint_states',lambda m:joints.append(m),10)]
    pub=node.create_publisher(Input,NS+'/servo_controller',10)
    def spin_until(predicate,timeout=10):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            if process is not None and process.poll() is not None:raise RuntimeError('test controller exited')
            rclpy.spin_once(node,timeout_sec=.05)
            if predicate():return
        raise RuntimeError('test wait timed out')
    def check(name,ok,details=None):
        record['checks'].append({'name':name,'passed':bool(ok),'details':details});save()
        if not ok:raise RuntimeError('check failed: '+name)
    def values(msg):return [(int(s.id),int(s.position)) for s in msg.servo_state]
    def command(kind,pairs,duration=1.):
        msg=Input();msg.position_unit=kind;msg.duration=float(duration)
        for i,p in pairs:
            s=InputPos();s.id=i;s.position=float(p);msg.position.append(s)
        before=len(bus);pub.publish(msg)
        spin_until(lambda:len(bus)>before)
        check('one_sink_message_'+str(before),len(bus)==before+1)
        return bus[-1]
    try:
        args=[sys.executable,str(Path(__file__).resolve()),'--child','--ros-args',
            '-r','__ns:='+NS,'--params-file',str(ROOT/'params.yaml'),
            '-r','ros_robot_controller/bus_servo/set_position:='+NS+'/sink/commands',
            '-r','ros_robot_controller/bus_servo/get_state:='+NS+'/stub/get_state',
            '-r',NS+'/ros_robot_controller/init_finish:='+NS+'/stub/init_finish']
        log=(ROOT/'controller.log').open('wb')
        process=subprocess.Popen(args,env=os.environ.copy(),cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        record['child_pid']=process.pid;record['child_argv']=args;save()
        spin_until(lambda:len(states)>=5 and len(joints)>=5 and pub.get_subscription_count()==1,20)
        end=time.monotonic()+1
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
        graph=node.get_node_names_and_namespaces()
        check('domain_graph_only_test_nodes',set(graph)=={('test_sink',NS),('controller_manager',NS),('servo_manager',NS)},graph)
        check('startup_no_bus_output',len(bus)==0)
        check('startup_named_cache_binding',values(states[-1])==[(6,500),(5,500),(4,500),(3,500),(2,500),(1,700)],values(states[-1]))
        check('startup_joint_states_zero',len(joints[-1].position)==6 and all(abs(x)<1e-10 for x in joints[-1].position))
        check('output_has_only_sink_subscriber',node.count_subscribers(NS+'/sink/commands')==1)
        for forbidden in (NS+'/ros_robot_controller/bus_servo/set_position','/ros_robot_controller/bus_servo/set_position'):
            check('unmapped_bus_no_publisher_'+forbidden,node.count_publishers(forbidden)==0)
        target=[(6,500),(5,600),(4,825),(3,110),(2,500),(1,300)]
        sent=command('pulse',target)
        check('pulse_forward_real_message',[(s.id,s.position) for s in sent.position]==target)
        spin_until(lambda:values(states[-1])==target)
        check('cache_message_tracks_synthetic_target',values(states[-1])==target)
        sent=command('rad',[(1,0.)]);check('rad_zero_gripper_700',[(s.id,s.position) for s in sent.position]==[(1,700)])
        sent=command('deg',[(6,24.)]);check('deg_joint1_600',[(s.id,s.position) for s in sent.position]==[(6,600)])
        sent=command('pulse',[(1,-5),(6,1002),(9,400)],.001)
        check('pulse_clamp_unknown_id_duration',[(s.id,s.position) for s in sent.position]==[(1,0),(6,1000)] and abs(sent.duration-.02)<1e-6)
        end=time.monotonic()+.5
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
        check('no_stub_hardware_read_or_init_calls',calls==[],calls)
        check('exact_four_synthetic_commands_sink_only',len(bus)==4)
        record.update(status='passed_real_ros_isolated',state_message_count=len(states),
            sink_commands=[{'duration':m.duration,'positions':[(s.id,s.position) for s in m.position]} for m in bus],
            actual_hardware_arrival_verified=False)
    except BaseException as exc:
        record.update(status='failed_stopped',error=repr(exc));raise
    finally:
        if process is not None:
            if process.poll() is None:
                os.killpg(process.pid,signal.SIGTERM)
                try:process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid,signal.SIGKILL);process.wait(timeout=3)
            record['child_terminated']=process.poll() is not None
            record['child_returncode']=process.returncode
        if log:log.close()
        node.destroy_node();rclpy.shutdown();save()
        print('__TEST_RESULT__'+json.dumps(record),flush=True)


if __name__=='__main__':
    if '--child' in sys.argv:
        sys.argv.remove('--child');child()
    else:parent()
