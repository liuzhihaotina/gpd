"""High-altitude tracking-proxy step proposal; never sends commands.

Uses measured current pulses only to calculate candidate targets. Requires a
caller-supplied local image Jacobian. It does not label proxy error as contact
error and never permits descent, closure, or execution.
"""
from dataclasses import asdict
import math
import numpy as np
from arm_visual_servo_external.protocol.bus_owner import Snapshot
from arm_visual_servo_external.vision.gripper_observation import GripperFeatures
from arm_visual_servo_external.vision.image_observation import ImageFeatures


def _valid_snapshot(snapshot, now):
    if (not isinstance(snapshot, Snapshot) or len(snapshot.samples) != 6
            or type(now) not in (int,float) or not math.isfinite(now)):
        return False, 'missing_six_axis_measured_snapshot'
    if tuple(s.servo_id for s in snapshot.samples) != (6,5,4,3,2,1):
        return False, 'missing_duplicate_or_wrong_order_measured_axes'
    if (not math.isfinite(snapshot.started_monotonic)
            or not math.isfinite(snapshot.finished_monotonic)
            or not 0 <= snapshot.finished_monotonic-snapshot.started_monotonic <= .8
            or snapshot.finished_monotonic > now):
        return False, 'snapshot_window_invalid'
    previous=None
    for s in snapshot.samples:
        if s.source != 'matching_hardware_reply' or type(s.value) is not int or not 0 <= s.value <= 1000:
            return False, 'snapshot_not_matching_hardware_measurement'
        if (not math.isfinite(s.sent_monotonic) or not math.isfinite(s.received_monotonic)
                or not snapshot.started_monotonic <= s.sent_monotonic < s.received_monotonic <= snapshot.finished_monotonic
                or (previous is not None and s.sent_monotonic <= previous)):
            return False, 'snapshot_read_times_invalid_or_overlapping'
        if not 0 <= now-s.received_monotonic <= .8:
            return False, 'snapshot_stale'
        previous=s.received_monotonic
    return True, ''


def propose_tracking_step(object_features: ImageFeatures, gripper: GripperFeatures,
                          snapshot: Snapshot, jacobian, ids, *, now,
                          model_reference_id, max_step=2):
    """Create bounded candidate pulse deltas from object/proxy image error.

    `proxy_visible` is sufficient for tracking diagnostics, including a clipped
    fingertip proxy, but only with a caller-supplied paired live frame and
    sequential measured snapshot. Timestamp/source metadata supplied by caller
    are NOT authenticated. `complete_visible` is reported separately and does
    not turn this into a grasp/clearance target. Result is proposal-only.
    """
    if type(now) not in (int,float) or not math.isfinite(now):
        return {'status':'HOLD','reasons':['invalid_current_clock'],
                'execution_allowed':False,'descent_allowed':False,'close_allowed':False}
    reasons=[]
    if not object_features.object_visible or object_features.center_xy_px is None:
        reasons.append('object_feature_unavailable')
    if not gripper.proxy_visible or gripper.center_xy_px is None:
        reasons.append('gripper_proxy_unavailable')
    if (object_features.frame_id != gripper.frame_id
            or object_features.image_sha256 != gripper.image_sha256
            or object_features.shape_hw != gripper.shape_hw):
        reasons.append('object_gripper_frame_mismatch')
    if object_features.source!='live_monotonic' or gripper.source!='live_monotonic':
        reasons.append('offline_frame_not_live')
    captured=object_features.captured_monotonic
    received=object_features.received_monotonic
    if (type(captured) not in (int,float) or type(received) not in (int,float)
            or not math.isfinite(captured) or not math.isfinite(received)
            or not 0 <= now-received <= .5 or not 0 <= received-captured <= .5):
        reasons.append('image_time_invalid_or_stale')
    ok, reason = _valid_snapshot(snapshot, now)
    if not ok: reasons.append(reason)
    elif type(captured) in (int,float) and math.isfinite(captured) and (
            captured < snapshot.finished_monotonic
            or captured-snapshot.finished_monotonic > .5):
        reasons.append('image_not_new_and_paired_after_hardware_state')
    if not isinstance(model_reference_id,str) or not model_reference_id:
        reasons.append('model_reference_id_missing')
    if type(max_step) is not int or not 1 <= max_step <= 3:
        reasons.append('invalid_step_limit')
    if reasons:
        return {'status':'HOLD','reasons':sorted(set(reasons)),'execution_allowed':False,
                'descent_allowed':False,'close_allowed':False}
    ids=tuple(ids)
    if len(ids)==0 or len(ids)!=len(set(ids)) or any(type(i) is not int or i not in (3,4,5,6) for i in ids):
        return {'status':'HOLD','reasons':['upstream_unique_ids_required'],'execution_allowed':False,
                'descent_allowed':False,'close_allowed':False}
    J=np.asarray(jacobian,float)
    if J.shape != (2,len(ids)) or not np.isfinite(J).all():
        return {'status':'HOLD','reasons':['invalid_local_image_jacobian'],'execution_allowed':False,
                'descent_allowed':False,'close_allowed':False}
    singular=np.linalg.svd(J,compute_uv=False)
    if len(singular)!=2 or singular[-1] < .05 or singular[0]/singular[-1] > 30:
        return {'status':'HOLD','reasons':['local_image_jacobian_unobservable'],'execution_allowed':False,
                'descent_allowed':False,'close_allowed':False}
    error=np.asarray(object_features.center_xy_px,float)-np.asarray(gripper.center_xy_px,float)
    delta=-J.T @ np.linalg.solve(J@J.T+.25*np.eye(2),error)
    if np.max(np.abs(delta)) > max_step: delta*=max_step/np.max(np.abs(delta))
    delta=np.rint(delta).astype(int)
    predicted=error+J@delta
    if not np.any(delta) or np.linalg.norm(predicted) >= np.linalg.norm(error):
        return {'status':'HOLD','reasons':['no_reducing_quantized_tracking_step'],'execution_allowed':False,
                'descent_allowed':False,'close_allowed':False,'error_xy_px':error.tolist(),
                'predicted_error_xy_px':predicted.tolist()}
    values=snapshot.values(); targets={i:values[i]+int(d) for i,d in zip(ids,delta) if d}
    if any(not 0 <= v <= 1000 for v in targets.values()):
        return {'status':'HOLD','reasons':['candidate_target_out_of_range'],'execution_allowed':False,
                'descent_allowed':False,'close_allowed':False}
    return {'status':'TRACKING_PROXY_PROPOSAL_ONLY','mode':'high_altitude_only',
            'metadata_provenance_authenticated':False,
            'local_jacobian_provenance_authenticated':False,
            'proxy_is_grasp_center':False,
            'error_xy_px':error.tolist(),'predicted_error_xy_px':predicted.tolist(),
            'current_measured_pulses_id6_to_id1':[values[i] for i in (6,5,4,3,2,1)],
            'candidate_deltas':{str(i):int(d) for i,d in zip(ids,delta) if d},
            'candidate_targets':{str(i):int(v) for i,v in targets.items()},
            'model_reference_id':model_reference_id,'image_frame_id':object_features.frame_id,
            'image_complete_gripper_geometry':gripper.complete_visible,
            'execution_allowed':False,'descent_allowed':False,'close_allowed':False,
            'requires_post_action_new_image':True,'requires_post_action_hardware_snapshot':True}
