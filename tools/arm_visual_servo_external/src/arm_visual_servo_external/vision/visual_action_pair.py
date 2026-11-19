"""Offline action-before/after RGB + measured-pulse pairing review.

No motion Owner exists. All supplied records, timestamps, source flags and
permissions are UNAUTHENTICATED claims. Even a complete structural pair only
supports inspecting a tracking-proxy response; it cannot train a trusted
Jacobian, authorize an action, or establish contact/clearance.
"""
import hashlib
import io
import math
from pathlib import Path

import numpy as np
from PIL import Image, UnidentifiedImageError

from arm_visual_servo_external.protocol.static_read_acceptance import audit_static_reads
from arm_visual_servo_external.vision.gripper_observation import (
    detect_gripper, object_to_gripper_proxy_error,
)
from arm_visual_servo_external.vision.image_observation import detect_red
from arm_visual_servo_external.vision.visual_baseline import CAPTURE_SCHEMA, MAX_IMAGE_BYTES, _time

STATE_SCHEMA='aurora-motion-owner-six-read-record-v1'
ACTION_SCHEMA='aurora-high-probe-action-record-v1'
IDS=(6,5,4,3,2,1)


def _frame(path, capture, name, reasons):
    try:
        file=Path(path)
        if not 0 < file.stat().st_size <= MAX_IMAGE_BYTES:
            raise ValueError('image_size_invalid')
        raw=file.read_bytes()
        if not 0 < len(raw) <= MAX_IMAGE_BYTES:
            raise ValueError('image_size_invalid')
        digest=hashlib.sha256(raw).hexdigest()
        with Image.open(io.BytesIO(raw)) as image:
            if (image.mode!='RGB' or image.format not in ('PNG','JPEG')
                    or not 0 < image.width <= 4096 or not 0 < image.height <= 4096):
                raise ValueError('rgb_png_or_jpeg_required')
            rgb=np.array(image)
    except (OSError, ValueError, TypeError, UnidentifiedImageError) as exc:
        reasons.append(name+'_rgb_missing_or_invalid:'+type(exc).__name__)
        return None
    if not isinstance(capture,dict) or capture.get('schema')!=CAPTURE_SCHEMA:
        reasons.append(name+'_capture_missing');return None
    if (capture.get('source')!='camera_live_capture_monotonic'
            or capture.get('clock_domain')!='linux_monotonic_same_boot'
            or capture.get('encoding')!='rgb8'
            or capture.get('image_sha256')!=digest
            or type(capture.get('width')) is not int or capture['width']!=rgb.shape[1]
            or type(capture.get('height')) is not int or capture['height']!=rgb.shape[0]
            or any(not isinstance(capture.get(key),str) or not capture[key]
                   for key in ('frame_id','session_id','boot_id','camera_id',
                               'object_id','reference_id'))
            or (isinstance(capture.get('frame_id'),str)
                and capture['frame_id'].startswith('offline:'))):
        reasons.append(name+'_rgb_capture_binding_invalid')
    start=capture.get('captured_monotonic');end=capture.get('received_monotonic')
    if not (_time(start) and _time(end) and 0<=end-start<=.5):
        reasons.append(name+'_rgb_capture_time_invalid')
    fid=capture.get('frame_id')
    if not isinstance(fid,str) or not fid:fid=name+':unbound'
    obj=detect_red(rgb,frame_id=fid)
    grip=detect_gripper(rgb,frame_id=fid)
    if not obj.object_visible or not grip.proxy_visible:
        reasons.append(name+'_object_or_gripper_proxy_unavailable')
        error=None
    else:error=object_to_gripper_proxy_error(obj,grip)
    return {'digest':digest,'capture':capture,'error':error,
            'shape':rgb.shape[:2],'proxy_complete':grip.complete_visible}


def _snapshot(record, name, reasons):
    if (not isinstance(record,dict) or record.get('schema')!=STATE_SCHEMA
            or not isinstance(record.get('reads'),list)):
        reasons.append(name+'_six_axis_record_missing');return None
    if (record.get('synthetic') is not False or record.get('test_only') is not False
            or record.get('origin')!='separately_authorized_motion_owner_review_record'
            or record.get('device_path')!='/dev/rrc'):
        reasons.append(name+'_state_origin_invalid')
    audit=audit_static_reads(record.get('reads'),boot_id=record.get('boot_id'),
                              owner_pid=record.get('owner_pid'),
                              session_id=record.get('session_id'))
    if not audit['accepted']:
        reasons.append(name+'_six_axis_audit_failed');return None
    rows=record['reads']
    if (rows[-1]['received_monotonic']-rows[0]['sent_monotonic']>.8
            or any(b['sent_monotonic']<=a['received_monotonic']
                   for a,b in zip(rows,rows[1:]))):
        reasons.append(name+'_read_window_not_sequential')
    return {'record':record,'start':rows[0]['sent_monotonic'],
            'finish':rows[-1]['received_monotonic'],
            'values':audit['values_id6_to_id1']}


def audit_action_pair(before_image, after_image=None, *, before_capture=None,
                      after_capture=None, before_state=None, after_state=None,
                      action=None):
    """Check one independently authorized hypothetical high probe, offline."""
    reasons=[]
    result={'schema':'aurora-rgb-high-probe-pair-offline-audit-v1',
            'status':'HOLD','reasons':reasons,
            'action_record_authenticated':False,
            'camera_and_hardware_provenance_authenticated':False,
            'local_jacobian_qualified':False,'model_usable_for_live_control':False,
            'motion_authorized':False,'tracking_execution_allowed':False,
            'descent_allowed':False,'close_allowed':False,'grasp_allowed':False,
            'new_image_and_hardware_delta_verified':False,
            'robot_contacted':False,'hardware_queried':False,'motion_sent':False}
    before=_frame(before_image,before_capture,'before',reasons)
    after=_frame(after_image,after_capture,'after',reasons) if after_image is not None else None
    if after_image is None:reasons.append('after_rgb_missing')
    initial=_snapshot(before_state,'before',reasons)
    final=_snapshot(after_state,'after',reasons)
    if isinstance(before_state,dict) and isinstance(after_state,dict):
        if any(before_state.get(k)!=after_state.get(k)
               for k in ('session_id','boot_id','owner_pid')):
            reasons.append('before_after_owner_or_session_changed')
    if not isinstance(action,dict) or action.get('schema')!=ACTION_SCHEMA:
        reasons.append('separate_high_probe_action_record_missing');action=None
    if before and after:
        if (before['digest']==after['digest'] or
                before['capture'].get('frame_id')==after['capture'].get('frame_id')):
            reasons.append('after_rgb_not_independent_new_frame')
        if before['shape']!=after['shape']:
            reasons.append('camera_image_shape_changed')
        for field in ('session_id','boot_id','camera_id','object_id','reference_id'):
            if before['capture'].get(field)!=after['capture'].get(field):
                reasons.append(field+'_changed_between_frames')
        result['before_error_xy_px']=before['error']
        result['after_error_xy_px']=after['error']
        result['proxy_complete_before_and_after']=(before['proxy_complete']
                                                   and after['proxy_complete'])
        result['error_semantics']='object_red_centroid_minus_dark_gripper_proxy_not_contact_geometry'
    if initial and final:
        if final['start']<=initial['finish']:
            reasons.append('after_state_not_new')
        if before and (before['capture'].get('session_id')!=initial['record'].get('session_id')
                       or before['capture'].get('boot_id')!=initial['record'].get('boot_id')):
            reasons.append('before_camera_state_session_mismatch')
        if after and (after['capture'].get('session_id')!=final['record'].get('session_id')
                      or after['capture'].get('boot_id')!=final['record'].get('boot_id')):
            reasons.append('after_camera_state_session_mismatch')
    elif before and initial:
        if (before['capture'].get('session_id')!=initial['record'].get('session_id')
                or before['capture'].get('boot_id')!=initial['record'].get('boot_id')):
            reasons.append('before_camera_state_session_mismatch')
    elif after and final:
        if (after['capture'].get('session_id')!=final['record'].get('session_id')
                or after['capture'].get('boot_id')!=final['record'].get('boot_id')):
            reasons.append('after_camera_state_session_mismatch')
    if action is not None:
        sid=action.get('servo_id');delta=action.get('delta');duration=action.get('duration_s')
        sent=action.get('sent_monotonic');target=action.get('target_pulse')
        if (action.get('mode')!='high_altitude_probe_only'
                or type(sid) is not int or sid not in (3,4,5,6)
                or type(delta) is not int or abs(delta)!=1
                or type(duration) not in (int,float) or not math.isfinite(duration)
                or not 1<=duration<=8 or not _time(sent)
                or type(target) is not int or not 0<=target<=1000
                or action.get('write_returned') is not True
                or action.get('send_uncertain') is not False
                or type(action.get('motion_write_count')) is not int
                or action['motion_write_count']!=1
                or action.get('height_clearance_independently_verified') is not True
                or action.get('offset_write') is not False
                or action.get('gripper_write') is not False
                or action.get('wrist_write') is not False
                or action.get('retry_performed') is not False):
            reasons.append('high_probe_scope_or_write_evidence_invalid')
        if (not isinstance(action.get('authorization_id'),str)
                or not action['authorization_id'].strip()
                or action['authorization_id'].startswith('PENDING_')
                or not isinstance(action.get('source_static_authorization_id'),str)
                or not action['source_static_authorization_id'].strip()
                or action['source_static_authorization_id'].startswith('PENDING_')
                or action.get('authorization_id')==action.get('source_static_authorization_id')):
            reasons.append('separate_motion_authorization_record_missing')
        if initial and final:
            if (action.get('session_id')!=initial['record'].get('session_id')
                    or action.get('boot_id')!=initial['record'].get('boot_id')):
                reasons.append('action_session_or_boot_mismatch')
            if type(sid) is int and sid in IDS and type(delta) is int and abs(delta)==1:
                pre=initial['values'];post=final['values'];index=IDS.index(sid)
                if (type(target) is not int or target!=pre[index]+delta
                        or any((b-a)!=(delta if j==index else 0)
                               for j,(a,b) in enumerate(zip(pre,post)))):
                    reasons.append('post_hardware_delta_not_one_axis_pulse')
                else:
                    result['measured_delta_id_to_pulse']={str(i):post[j]-pre[j]
                                                          for j,i in enumerate(IDS)}
            if _time(sent) and type(duration) in (int,float) and math.isfinite(duration):
                if (not initial['finish']<sent
                        or not sent+duration<final['start']):
                    reasons.append('action_not_between_settled_state_windows')
        if before and _time(sent) and _time(before['capture'].get('received_monotonic')):
            if not before['capture']['received_monotonic']<sent:
                reasons.append('before_rgb_not_before_action')
        close=action.get('close')
        if (not isinstance(close,dict) or close.get('thread_exited') is not True
                or close.get('fd_clear') is not True
                or close.get('process_exited') is not True
                or not _time(close.get('verified_monotonic'))):
            reasons.append('motion_owner_close_release_unverified')
        elif after and _time(after['capture'].get('received_monotonic')) and (
                close['verified_monotonic']<=after['capture']['received_monotonic']):
            reasons.append('motion_owner_close_not_after_rgb')
    if initial and before and _time(before['capture'].get('captured_monotonic')):
        gap=before['capture']['captured_monotonic']-initial['finish']
        if not 0<gap<=.5:reasons.append('before_rgb_not_paired_after_state')
    if final and after and _time(after['capture'].get('captured_monotonic')):
        gap=after['capture']['captured_monotonic']-final['finish']
        if not 0<gap<=.5:reasons.append('after_rgb_not_paired_after_state')
    result['reasons']=sorted(set(reasons))
    if not reasons:
        result['status']='STRUCTURAL_ACTION_PAIR_REVIEW_ONLY'
        result['tracking_proxy_change_px']=tuple(b-a for a,b in zip(before['error'],after['error']))
        result['note']='One caller-supplied pair; not authenticated, not a Jacobian, not a motion permit.'
    return result


__all__=['ACTION_SCHEMA','STATE_SCHEMA','audit_action_pair']
