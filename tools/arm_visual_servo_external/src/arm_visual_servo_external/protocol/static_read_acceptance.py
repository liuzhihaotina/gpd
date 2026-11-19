"""Offline acceptance audit for a six-servo static read result.

Consumes a supplied record only. Does not send/read/retry, open serial, or
publish state. A pass means record structure/provenance gates pass, not that
mechanical pose or TCP is physically verified.
"""
import math

READ_ORDER=(6,5,4,3,2,1)


def audit_static_reads(records, *, boot_id, owner_pid, session_id):
    reasons=[]
    if not isinstance(boot_id,str) or not boot_id: reasons.append('boot_id_missing')
    if type(owner_pid) is not int or owner_pid<=0: reasons.append('owner_pid_invalid')
    if not isinstance(session_id,str) or not session_id: reasons.append('session_id_missing')
    if not isinstance(records,list) or len(records)!=6:
        reasons.append('exactly_six_single_axis_reads_required')
        records=[] if not isinstance(records,list) else records
    ids=[]
    values={}
    for index,row in enumerate(records):
        if not isinstance(row,dict):
            reasons.append(f'read_{index}_record_invalid');continue
        sid=row.get('servo_id');ids.append(sid)
        if sid != (READ_ORDER[index] if index<len(READ_ORDER) else None): reasons.append(f'read_{index}_order_invalid')
        if row.get('session_id') != session_id: reasons.append(f'read_{sid}_session_mismatch')
        if row.get('boot_id') != boot_id: reasons.append(f'read_{sid}_boot_mismatch')
        if row.get('owner_pid') != owner_pid: reasons.append(f'read_{sid}_owner_mismatch')
        if row.get('sequence') != index+1: reasons.append(f'read_{sid}_sequence_invalid')
        if row.get('status')!='matching_reply_received': reasons.append(f'read_{sid}_status_invalid')
        if row.get('wire_id_command_matched') is not True: reasons.append(f'read_{sid}_wire_match_missing')
        if row.get('target_cache_used') is not False: reasons.append(f'read_{sid}_cache_used')
        if row.get('automatic_retry_allowed') is not False: reasons.append(f'read_{sid}_retry_flag_invalid')
        if row.get('hardware_sample_freshness_proven') is not False: reasons.append(f'read_{sid}_freshness_overclaim')
        if row.get('source')!='matching_hardware_reply': reasons.append(f'read_{sid}_source_invalid')
        value=row.get('value')
        if type(value) is not int or not 0<=value<=1000: reasons.append(f'read_{sid}_value_invalid')
        else: values[str(sid)]=value
        sent=row.get('sent_monotonic');received=row.get('received_monotonic')
        if (type(sent) not in (int,float) or type(received) not in (int,float)
                or not math.isfinite(sent) or not math.isfinite(received) or not sent<received):
            reasons.append(f'read_{sid}_timestamps_invalid')
        if row.get('command')!='position': reasons.append(f'read_{sid}_not_position_only')
        if row.get('offset_write') is not False or row.get('motion_write') is not False:
            reasons.append(f'read_{sid}_write_side_effect_flag')
    received=[r.get('received_monotonic') for r in records if isinstance(r,dict)]
    if len(received)==len(records) and any(type(t) not in (int,float) or not math.isfinite(t) for t in received):
        reasons.append('cross_read_time_invalid')
    elif len(received)==len(records) and any(b<=a for a,b in zip(received,received[1:])):
        reasons.append('cross_read_time_not_strictly_increasing')
    if ids != list(READ_ORDER): reasons.append('read_order_or_duplicate_axis_invalid')
    return {'schema':'aurora-static-six-read-acceptance-v1','session_id':session_id,
            'boot_id':boot_id,'owner_pid':owner_pid,'read_order':ids,
            'values_id6_to_id1':[values.get(str(i)) for i in READ_ORDER],
            'records_are_sequential_not_synchronous':True,
            'accepted':not reasons,'reasons':sorted(set(reasons)),
            'hardware_pose_physically_verified':False,'joint_states_publish_allowed':False,
            'motion_authorized':False,'retry_performed':False}
