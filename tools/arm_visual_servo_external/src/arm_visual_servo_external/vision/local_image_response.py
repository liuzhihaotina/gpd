"""Offline numeric fitting of pulse-to-RGB tracking-proxy response.

Inputs are caller-supplied, including the `source` string. A good least-squares
fit does NOT authenticate a motion, camera, owner, or hardware read. Output
never qualifies a model for live control and never authorizes motion. A
separate trusted runtime/evidence pipeline does not exist yet.
"""
import hashlib
import json
import math

import numpy as np


def _result(*, numeric_fit_valid=False, reasons=(), **fields):
    return {'status':'NUMERIC_FIT_REVIEW_ONLY' if numeric_fit_valid else 'HOLD',
            'numeric_fit_valid':numeric_fit_valid, 'qualified':False,
            'provenance_authenticated':False,
            'model_usable_for_live_control':False,
            'motion_authorized':False,
            'reasons':sorted(set(reasons)),**fields}


def fit_local_jacobian(records, *, ids, reference_id, max_condition=30., max_residual_px=1.):
    """Fit numbers only. Never turn a claimed source into control permission."""
    reasons=[]
    if not isinstance(records,list) or len(records)<3:
        reasons.append('need_at_least_three_post_action_pairs')
    if (not isinstance(ids,(list,tuple)) or not ids
            or any(type(i) is not int or i not in (3,4,5,6) for i in ids)
            or len(ids)!=len(set(ids))):
        reasons.append('invalid_upstream_axis_set')
    if not isinstance(reference_id,str) or not reference_id.strip():
        reasons.append('reference_id_required')
    if (type(max_condition) not in (int,float) or not math.isfinite(max_condition)
            or not 1 <= max_condition <= 30
            or type(max_residual_px) not in (int,float) or not math.isfinite(max_residual_px)
            or not 0 < max_residual_px <= 1):
        reasons.append('fit_limits_invalid')
    if reasons:return _result(reasons=reasons)
    X=[];Y=[];seen=set();after_frames=set()
    for k,r in enumerate(records):
        if not isinstance(r,dict):
            reasons.append(f'sample_{k}_invalid');continue
        if r.get('reference_id')!=reference_id:
            reasons.append(f'sample_{k}_reference_mismatch')
        if r.get('source') not in ('structural_pair_review_only',
                                   'measured_hardware_action_and_new_image'):
            reasons.append(f'sample_{k}_untrusted_source')
        try:
            before=np.asarray(r.get('error_before_px'),float)
            after=np.asarray(r.get('error_after_px'),float)
            delta=np.asarray(r.get('measured_delta_id_to_pulse'),float)
        except (ValueError,TypeError,OverflowError):
            reasons.append(f'sample_{k}_shape_or_finite_invalid');continue
        if (before.shape!=(2,) or after.shape!=(2,) or delta.shape!=(len(ids),)
                or not np.isfinite(before).all() or not np.isfinite(after).all()
                or not np.isfinite(delta).all()):
            reasons.append(f'sample_{k}_shape_or_finite_invalid');continue
        if np.count_nonzero(delta)!=1 or not np.all(np.isin(delta,(-1.,0.,1.))):
            reasons.append(f'sample_{k}_not_single_axis_one_pulse');continue
        change=after-before
        if not np.isfinite(change).all():
            reasons.append(f'sample_{k}_error_difference_invalid');continue
        bid=r.get('frame_before_id');aid=r.get('frame_after_id')
        if (not isinstance(bid,str) or not bid or not isinstance(aid,str)
                or not aid or bid==aid or aid in after_frames):
            reasons.append(f'sample_{k}_not_new_frame')
        after_frames.add(aid)
        sent=r.get('action_sent_stamp');stamp=r.get('frame_after_stamp')
        if (type(sent) not in (int,float) or type(stamp) not in (int,float)
                or not math.isfinite(sent) or not math.isfinite(stamp)
                or not sent<stamp):
            reasons.append(f'sample_{k}_not_post_action')
        token=(tuple(delta),tuple(change))
        if token in seen:reasons.append(f'sample_{k}_duplicate')
        seen.add(token);X.append(delta);Y.append(change)
    if reasons:return _result(reasons=reasons)
    X=np.asarray(X);Y=np.asarray(Y)
    if np.linalg.matrix_rank(X)<len(ids):
        return _result(reasons=['insufficient_independent_excitation'])
    cond=float(np.linalg.cond(X))
    if not math.isfinite(cond) or cond>max_condition:
        return _result(reasons=['excitation_ill_conditioned'],condition_number=cond)
    J=np.linalg.lstsq(X,Y,rcond=None)[0].T
    residual=Y-X@J.T
    rms=float(np.sqrt(np.mean(residual**2)))
    if not np.isfinite(J).all() or rms>max_residual_px:
        return _result(reasons=['fit_residual_exceeds_limit'],
                       jacobian=J.tolist(),residual_rms_px=rms)
    singular=np.linalg.svd(J,compute_uv=False)
    if len(singular)<2 or singular[-1]<.05 or singular[0]/singular[-1]>30:
        return _result(reasons=['image_task_unobservable'],jacobian=J.tolist(),
                       singular_values=singular.tolist())
    body={'ids':list(ids),'reference_id':reference_id,
          'jacobian_px_per_pulse':J.tolist(),'training_pair_count':len(records),
          'excitation_condition':cond,'residual_rms_px':rms,
          'scope':'numeric tracking-proxy response only; local reference/pose regime',
          'provenance_authenticated':False,'model_usable_for_live_control':False,
          'motion_authorized':False}
    body['model_sha256']=hashlib.sha256(json.dumps(body,sort_keys=True,
                                    separators=(',',':')).encode()).hexdigest()
    return _result(numeric_fit_valid=True,reasons=['input_provenance_not_authenticated'],
                   model=body)
