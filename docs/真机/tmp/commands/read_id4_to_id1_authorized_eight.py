#!/usr/bin/env python3
"""Exactly eight authorized static reads; container-local ROS client.

No hardware retries, no motion, no parameter writes. Persistent attempt journal
prevents repeating this series after client/SSH uncertainty.
"""
import json
import math
import os
from pathlib import Path
import time

import rclpy
from rcl_interfaces.srv import GetParameters
from ros_robot_controller_msgs.srv import GetBusServoState
from ros_robot_controller_msgs.msg import GetBusServoCmd
from std_msgs.msg import String

root = Path(__file__).resolve().parent
output = root/'id4_to_id1_eight_reads.json'
# Fail before ROS setup if this authorized series was ever started.
with output.open('x') as f:
    json.dump({'status':'started_do_not_repeat','attempted_calls':0}, f)
record = {'schema':'v4-id4-to-id1-eight-reads-v1',
          'plan':[[i,k] for i in (4,3,2,1) for k in ('position','offset')],
          'planned_calls':8, 'attempted_calls':0, 'interval_s':1., 'rows':[],
          'automatic_retry':False, 'motion_sent':False, 'offset_written_or_saved':False,
          'normal_motion_control_restored':False}


def save():
    tmp=output.with_suffix('.tmp')
    with tmp.open('w') as f:
        json.dump(record,f,indent=2,allow_nan=False)
        f.write('\n');f.flush();os.fsync(f.fileno())
    os.replace(tmp,output)


rclpy.init()
node=rclpy.create_node('authorized_id4_to_id1_eight_static_reads')
logs=[]
subscription=node.create_subscription(String,
    '/ros_robot_controller/bus_servo/diagnostic_read_result',
    lambda m:logs.append(json.loads(m.data)),10)
try:
    pc=node.create_client(GetParameters,'/ros_robot_controller/get_parameters')
    if not pc.wait_for_service(timeout_sec=8):raise RuntimeError('params unavailable')
    req=GetParameters.Request();req.names=['diagnostic_readback','diagnostic_servo_id']
    future=pc.call_async(req);rclpy.spin_until_future_complete(node,future,timeout_sec=5)
    if not future.done() or future.result() is None:raise RuntimeError('params timeout')
    values=future.result().values
    if (len(values)!=2 or values[0].type!=1 or not values[0].bool_value
            or values[1].type!=2 or values[1].integer_value!=6):
        raise RuntimeError('wrong diagnostic mode')
    client=node.create_client(GetBusServoState,
                             '/ros_robot_controller/bus_servo/read_one_diagnostic')
    if not client.wait_for_service(timeout_sec=8):raise RuntimeError('service unavailable')
    end=time.monotonic()+2
    while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.1)
    if logs:raise RuntimeError('other reader detected before series')
    for index,(servo_id,kind) in enumerate(record['plan']):
        if index:
            end=time.monotonic()+1
            while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
        if len(logs)!=index:raise RuntimeError('unexpected reader/log before next request')
        req=GetBusServoState.Request();cmd=GetBusServoCmd();cmd.id=servo_id
        setattr(cmd,'get_'+kind,1);req.cmd=[cmd]
        row={'index':index,'servo_id':servo_id,'kind':kind,'status':'attempt_uncertain'}
        record['rows'].append(row);record['attempted_calls']+=1;save()
        start=time.monotonic();future=client.call_async(req)
        rclpy.spin_until_future_complete(node,future,timeout_sec=3)
        row['client_elapsed_s']=time.monotonic()-start
        if not future.done() or future.result() is None:raise RuntimeError('timeout; stop no retry')
        response=future.result();row['service_success']=response.success
        row['typed_state']=[{'present_id':list(s.present_id),'position':list(s.position),
                             'offset':list(s.offset)} for s in response.state]
        end=time.monotonic()+2
        while time.monotonic()<end and len(logs)<index+1:
            rclpy.spin_once(node,timeout_sec=.1)
        if len(logs)!=index+1:raise RuntimeError('missing/ambiguous provenance')
        d=logs[index];row['diagnostic_log']=d
        other='offset' if kind=='position' else 'position'
        valid_typed=(response.success and len(response.state)==1
                     and list(response.state[0].present_id)==[servo_id]
                     and len(getattr(response.state[0],kind))==1
                     and len(getattr(response.state[0],other))==0)
        if not valid_typed:raise RuntimeError('invalid typed response')
        limits=(0,1000) if kind=='position' else (-125,125)
        if (d.get('servo_id')!=servo_id or d.get('command')!=(5 if kind=='position' else 34)
                or d.get('status')!='matching_reply_received'
                or d.get('wire_id_command_matched') is not True
                or d.get('target_cache_used') is not False or d.get('discarded_packets')!=0
                or type(d.get('value')) is not int or not limits[0]<=d['value']<=limits[1]
                or d['value']!=getattr(response.state[0],kind)[0]):
            raise RuntimeError('invalid read provenance')
        dt=d['received_monotonic']-d['sent_monotonic']
        if not math.isfinite(dt) or not 0<=dt<=.3:raise RuntimeError('invalid timestamps')
        row.update(value=d['value'],bus_roundtrip_s=dt,status='matching_reply_received')
        save()
        print('READ',index,'ID'+str(servo_id),kind,d['value'],'roundtrip_s',dt,flush=True)
    record['status']='eight_matching_replies_received_stop';save()
    print('__RESULT__'+json.dumps(record,allow_nan=False),flush=True)
except Exception as exc:
    record.update(status='stopped_no_retry',error=str(exc));save()
    print('__RESULT__'+json.dumps(record),flush=True)
    raise
finally:
    node.destroy_node();rclpy.shutdown()
