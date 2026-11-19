#!/usr/bin/env python3
"""One authorized nominal10mm descent, IDs5/4/3, current-boot guarded.

No retries, homing, wrist/gripper writes, hardware reads or mode changes.
A target-cache match is not a measurement of mechanical arrival.
"""
import hashlib
import json
import os
from pathlib import Path
import time

ROOT=Path(__file__).resolve().parent
CONFIG=json.loads((ROOT/'config.json').read_text())
OUTPUT=ROOT/'result.json'
with OUTPUT.open('x') as f:
    json.dump({'status':'started_do_not_repeat','publish_attempts':0},f)
record={'schema':'authorized-random-block-down10-only-v1','publish_attempts':0,
        'command_ids':[5,4,3],'duration_s':8.,'id6_written':False,
        'id2_written':False,'id1_written':False,'hardware_queries':0,
        'mode_changed':False,'automatic_retry':False,
        'physical_arrival_verified':False,'further_motion_authorized':False}


def save():
    tmp=OUTPUT.with_suffix('.tmp')
    with tmp.open('w') as f:
        json.dump(record,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
    os.replace(tmp,OUTPUT)


def process_guard():
    assert Path('/proc/sys/kernel/random/boot_id').read_text().strip()==CONFIG['boot_id'],'boot changed'
    for proc in CONFIG['processes']:
        if proc['pid'] not in (2110,2111,2113,2115,2117):continue
        p=Path('/proc')/str(proc['pid'])
        argv=[v.decode() for v in (p/'cmdline').read_bytes().split(b'\0') if v]
        assert argv==proc['argv'],'process identity changed'
        status=(p/'status').read_text()
        assert 'T (stopped)' not in status and 'Z (zombie)' not in status,'process stopped'
    owners=[]
    for p in Path('/proc').iterdir():
        if not p.name.isdigit():continue
        try:
            for fd in (p/'fd').iterdir():
                if os.path.realpath(fd)==os.path.realpath('/dev/rrc'):
                    owners.append(int(p.name));break
        except OSError:pass
    assert owners==[2111],'serial ownership changed'
    for path,digest in CONFIG['hashes'].items():
        assert hashlib.sha256(Path(path).read_bytes()).hexdigest()==digest,'module/config changed'
    return owners


node=None
try:
    record['serial_owners_before']=process_guard();save()
    import rclpy
    from servo_controller_msgs.msg import ServoStateList,ServosPosition,ServoPosition
    from rcl_interfaces.srv import GetParameters
    rclpy.init();node=rclpy.create_node('authorized_random_block_down10_once')
    states={};received={}
    def callback(msg):
        for s in msg.servo_state:
            states[int(s.id)]=int(s.position);received[int(s.id)]=time.monotonic()
    sub=node.create_subscription(ServoStateList,'/controller_manager/servo_states',callback,10)
    pub=node.create_publisher(ServosPosition,'/servo_controller',1)
    client=node.create_client(GetParameters,'/ros_robot_controller/get_parameters')
    if not client.wait_for_service(timeout_sec=5):raise RuntimeError('mode params unavailable')
    req=GetParameters.Request();req.names=['diagnostic_readback']
    future=client.call_async(req);rclpy.spin_until_future_complete(node,future,timeout_sec=5)
    if not future.done() or future.result() is None:raise RuntimeError('mode params timeout')
    v=future.result().values
    if len(v)!=1 or v[0].type!=1 or v[0].bool_value:raise RuntimeError('wrong diagnostic mode')
    expected={6:500,5:472,4:762,3:184,2:500,1:300}
    target={6:500,5:479,4:795,3:209,2:500,1:300}
    end=time.monotonic()+6;valid_since=None
    while time.monotonic()<end:
        rclpy.spin_once(node,timeout_sec=.1)
        fresh=all(i in received and time.monotonic()-received[i]<.5 for i in expected)
        valid=fresh and states==expected and pub.get_subscription_count()==1
        if valid:
            if valid_since is None:valid_since=time.monotonic()
            if time.monotonic()-valid_since>=1:break
        else:valid_since=None
    else:raise RuntimeError('high start target cache or single subscriber check failed')
    endpoints=node.get_subscriptions_info_by_topic('/servo_controller')
    if len(endpoints)!=1 or endpoints[0].node_name!='controller_manager':
        raise RuntimeError('unexpected servo_controller subscriber')
    record['before_target_cache']=dict(states);record['expected_start_cache']=expected
    record['target_cache_id6_to_id1']=[target[i] for i in (6,5,4,3,2,1)]
    msg=ServosPosition();msg.duration=8.;msg.position_unit='pulse'
    for sid in (5,4,3):
        item=ServoPosition();item.id=sid;item.position=float(target[sid]);msg.position.append(item)
    process_guard()
    record['status']='publish_attempt_uncertain_do_not_retry'
    record['publish_attempts']=1;save()
    sent=time.monotonic();pub.publish(msg)
    record['publish_returned']=True;record['published_monotonic']=sent;save()
    print('SENT_ONCE IDs5/4/3=[479,795,209], duration8s; no ID1/ID2/ID6 command',flush=True)
    end=sent+10
    while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.1)
    fresh=all(received.get(i,0)>sent+8 and time.monotonic()-received[i]<1 for i in target)
    record['after_target_cache']=dict(states)
    record['target_cache_matches']=fresh and states==target
    record['serial_owners_after']=process_guard()
    if not record['target_cache_matches']:raise RuntimeError('post-command target cache mismatch; no retry')
    record['status']='single_down10_command_published_cache_matched_stop_for_operator'
    save();print('__DOWN_RESULT__'+json.dumps(record),flush=True)
except BaseException as exc:
    record.update(status='stopped_no_retry_requires_inspection',error=repr(exc));save()
    print('__DOWN_RESULT__'+json.dumps(record),flush=True);raise
finally:
    if node is not None:node.destroy_node();rclpy.shutdown()
