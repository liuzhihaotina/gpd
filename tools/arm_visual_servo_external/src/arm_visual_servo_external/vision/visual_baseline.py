"""Offline audit of one RGB tracking baseline and sequential static reads.

Reads a supplied RGB file and metadata only. Records are caller-supplied and
NOT authenticated: even a structurally reviewable result is never a live pose,
motion permit, grasp center, clearance proof or valid local Jacobian. No camera,
network, robot, SDK, ROS, serial or clock-retiming side effects.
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

CAPTURE_SCHEMA = 'aurora-rgb-capture-record-v1'
STATE_SCHEMA = 'aurora-static-six-read-record-v1'
MAX_IMAGE_BYTES = 16 * 1024 * 1024


def _time(value):
    return type(value) in (int, float) and math.isfinite(value) and value >= 0


def audit_visual_baseline(image_path, *, capture=None, state=None):
    """Audit metadata relations; never assert fresh/live or authenticated IO.

    Both records must be bound to one session and Linux monotonic boot clock.
    ``state`` includes exactly six sequential position replies and separately
    supplied Owner close evidence. File hash binds RGB bytes, not camera truth.
    """
    reasons=[]
    result={'schema':'aurora-rgb-static-baseline-offline-audit-v1',
            'status':'HOLD','reasons':reasons,'image_file_sha256':None,
            'object_center_xy_px':None,'gripper_proxy_center_xy_px':None,
            'proxy_error_xy_px':None,'proxy_complete_visible':False,
            'proxy_is_grasp_or_contact_center':False,
            'six_reads_sequential_not_synchronous':True,
            'camera_and_hardware_provenance_authenticated':False,
            'current_live_freshness_proven':False,
            'local_jacobian_qualified':False,'motion_authorized':False,
            'tracking_execution_allowed':False,'descent_allowed':False,
            'close_allowed':False,'grasp_allowed':False,
            'robot_contacted':False,'hardware_queried':False}
    rgb=None
    try:
        path=Path(image_path)
        if path.stat().st_size>MAX_IMAGE_BYTES:
            raise ValueError('image_oversized')
        raw=path.read_bytes()
        if not raw or len(raw)>MAX_IMAGE_BYTES:
            raise ValueError('image_empty_or_oversized')
        result['image_file_sha256']=hashlib.sha256(raw).hexdigest()
        with Image.open(io.BytesIO(raw)) as image:
            if image.mode!='RGB' or image.format not in ('PNG','JPEG'):
                raise ValueError('rgb_png_or_jpeg_required')
            if not 0 < image.width <= 4096 or not 0 < image.height <= 4096:
                raise ValueError('image_dimensions_out_of_bounds')
            rgb=np.array(image)
    except (OSError, ValueError, UnidentifiedImageError) as exc:
        reasons.append('rgb_image_unavailable_or_invalid:'+type(exc).__name__)

    if not isinstance(capture,dict) or capture.get('schema')!=CAPTURE_SCHEMA:
        reasons.append('same_session_monotonic_rgb_capture_record_missing')
        capture=None
    if not isinstance(state,dict) or state.get('schema')!=STATE_SCHEMA:
        reasons.append('six_axis_static_read_record_missing')
        state=None
    if rgb is not None:
        frame_id=(capture.get('frame_id') if capture is not None else None)
        if not isinstance(frame_id,str) or not frame_id.strip():
            frame_id='offline:'+result['image_file_sha256']
        obj=detect_red(rgb,frame_id=frame_id)
        grip=detect_gripper(rgb,frame_id=frame_id)
        result['object_center_xy_px']=obj.center_xy_px
        result['gripper_proxy_center_xy_px']=grip.center_xy_px
        result['proxy_complete_visible']=grip.complete_visible
        result['object_definition']=obj.center_definition
        result['gripper_definition']=grip.feature_definition
        if not obj.object_visible:reasons.append('rgb_object_feature_unavailable')
        if not grip.proxy_visible:reasons.append('rgb_gripper_proxy_unavailable')
        if obj.object_visible and grip.proxy_visible:
            result['proxy_error_xy_px']=object_to_gripper_proxy_error(obj,grip)
        if not grip.complete_visible:
            # A clipped proxy is usable for diagnostics only. Do not confuse
            # it with contact geometry, even when metadata is otherwise valid.
            result['contact_geometry_status']='INCOMPLETE_OR_UNVERIFIED'
        else:
            result['contact_geometry_status']='UNVERIFIED_PROXY_ONLY'

    if capture is not None:
        if (capture.get('source')!='camera_live_capture_monotonic'
                or capture.get('clock_domain')!='linux_monotonic_same_boot'
                or not isinstance(capture.get('session_id'),str) or not capture['session_id']
                or not isinstance(capture.get('boot_id'),str) or not capture['boot_id']
                or not isinstance(capture.get('frame_id'),str) or not capture['frame_id']
                or capture['frame_id'].startswith('offline:')):
            reasons.append('camera_source_or_session_unbound')
        if (rgb is None or capture.get('image_sha256')!=result['image_file_sha256']
                or type(capture.get('width')) is not int or capture['width']!=rgb.shape[1]
                or type(capture.get('height')) is not int or capture['height']!=rgb.shape[0]
                or capture.get('encoding')!='rgb8'):
            reasons.append('camera_rgb_bytes_or_shape_mismatch')
        start=capture.get('captured_monotonic')
        received=capture.get('received_monotonic')
        if not (_time(start) and _time(received) and 0 <= received-start <= .5):
            reasons.append('camera_monotonic_time_invalid')

    if state is not None:
        if (state.get('synthetic') is not False or state.get('test_only') is not False
                or state.get('origin')!='external_static_owner'):
            reasons.append('static_read_synthetic_or_origin_invalid')
        audit=audit_static_reads(state.get('reads'),boot_id=state.get('boot_id'),
                                  owner_pid=state.get('owner_pid'),
                                  session_id=state.get('session_id'))
        if not audit['accepted']:
            reasons.append('six_axis_static_read_audit_failed')
            result['read_audit_reasons']=audit['reasons']
        close=state.get('close')
        if (not isinstance(close,dict) or close.get('thread_exited') is not True
                or close.get('fd_clear') is not True
                or close.get('process_exited') is not True):
            reasons.append('owner_close_release_unverified')
        if audit['accepted']:
            rows=state['reads']
            if (rows[-1]['received_monotonic']-rows[0]['sent_monotonic']>.8
                    or any(b['sent_monotonic']<=a['received_monotonic']
                           for a,b in zip(rows,rows[1:]))):
                reasons.append('six_axis_window_not_bounded_or_sequential')
        if capture is not None:
            if (capture.get('session_id')!=state.get('session_id')
                    or capture.get('boot_id')!=state.get('boot_id')):
                reasons.append('camera_static_session_or_boot_mismatch')
            if audit['accepted'] and _time(capture.get('captured_monotonic')):
                gap=capture['captured_monotonic']-state['reads'][-1]['received_monotonic']
                if not 0 < gap <= 2.0:
                    reasons.append('rgb_not_new_after_static_reads_or_unpaired')
    result['reasons']=sorted(set(reasons))
    if not reasons:
        result['status']='STRUCTURAL_BASELINE_REVIEW_ONLY'
        result['note']='Metadata/hash/time checks only; supplied source flags and replies are not authenticated. No motion or grasp permit.'
    return result


__all__=['CAPTURE_SCHEMA','STATE_SCHEMA','audit_visual_baseline']
