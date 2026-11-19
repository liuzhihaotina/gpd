"""Fail-closed schema/provenance checks for grasp-reference candidates.

This checks file/metadata linkage only. It does not authenticate human annotation,
prove physical truth, or grant runtime/motion authorization.
"""
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path

SCHEMA = 'aurora-grasp-reference-candidate-v1'
REQUIRED = ('reference_id', 'source_image', 'capture', 'measured_state',
            'gripper_geometry', 'success_evidence', 'scope')


def sha256(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda: f.read(1024*1024), b''):
            h.update(block)
    return h.hexdigest()


def _valid_hash(value):
    return (isinstance(value, str) and len(value) == 64
            and all(c in '0123456789abcdef' for c in value))


def qualify_candidate(candidate, *, evidence_root):
    """Return eligibility audit; never means motion-ready or truth-authenticated."""
    reasons = []
    if not isinstance(candidate, dict) or candidate.get('schema') != SCHEMA:
        return {'qualified_for_reference_review': False, 'reasons':['schema_invalid'],
                'motion_authorized':False, 'truth_authenticated':False}
    for key in REQUIRED:
        if key not in candidate: reasons.append('missing_'+key)
    if reasons:
        return {'qualified_for_reference_review':False,'reasons':sorted(set(reasons)),
                'motion_authorized':False,'truth_authenticated':False}
    root=Path(evidence_root).resolve()

    def artifact(block, label):
        if not isinstance(block, dict):
            reasons.append(label+'_record_invalid'); return None
        rel=block.get('path'); expected=block.get('sha256')
        if not isinstance(rel,str) or not _valid_hash(expected):
            reasons.append(label+'_provenance_invalid'); return None
        p=(root/rel).resolve()
        if p != root and root not in p.parents:
            reasons.append(label+'_path_escape'); return None
        if not p.is_file(): reasons.append(label+'_file_missing'); return None
        actual=sha256(p)
        if actual != expected: reasons.append(label+'_hash_mismatch'); return None
        return p

    image=artifact(candidate['source_image'],'source_image')
    if image and image.suffix.lower() not in ('.png','.jpg','.jpeg'):
        reasons.append('source_image_not_rgb_file')
    capture=candidate['capture']
    state=candidate['measured_state']
    geom=candidate['gripper_geometry']
    success=candidate['success_evidence']
    scope=candidate['scope']
    if not isinstance(capture,dict) or capture.get('phase') != 'pre_close' or capture.get('gripper_open') is not True:
        reasons.append('not_verified_preclose_open_frame')
    if not isinstance(capture,dict) or not isinstance(capture.get('frame_id'),str) or not capture.get('frame_id'):
        reasons.append('frame_identity_missing')
    stamp=capture.get('capture_monotonic') if isinstance(capture,dict) else None
    if type(stamp) not in (int,float) or not math.isfinite(stamp): reasons.append('capture_time_missing')
    if not isinstance(state,dict):
        reasons.append('measured_state_invalid')
    else:
        state_file=artifact(state.get('record'),'state_record')
        if state.get('source') != 'matching_hardware_reply' or state.get('axes_id6_to_id1') != [6,5,4,3,2,1]:
            reasons.append('six_axis_hardware_provenance_missing')
        pulses=state.get('pulses_id6_to_id1')
        if (not isinstance(pulses,list) or len(pulses)!=6
                or any(type(v) is not int or not 0<=v<=1000 for v in pulses)):
            reasons.append('six_axis_snapshot_invalid')
        st=state.get('capture_monotonic')
        if type(st) not in (int,float) or not math.isfinite(st) or type(stamp) not in (int,float) or abs(st-stamp)>.1:
            reasons.append('state_image_time_unbound')
        if state_file and state.get('record_format') == 'json':
            try:
                loaded=json.loads(state_file.read_text())
                if loaded.get('source') != 'matching_hardware_reply' or loaded.get('pulses_id6_to_id1') != pulses:
                    reasons.append('state_record_content_mismatch')
            except Exception: reasons.append('state_record_unreadable')
    if not isinstance(geom,dict):
        reasons.append('gripper_geometry_invalid')
    else:
        if geom.get('source') != 'visible_gripper_annotation': reasons.append('gripper_not_visibly_annotated')
        points=geom.get('contact_points_xy_px')
        target=geom.get('target_xy_px')
        if (not isinstance(points,list) or len(points)!=4
                or any(not isinstance(pt,list) or len(pt)!=2 or any(type(v) not in (int,float) or not math.isfinite(v) for v in pt) for pt in points)):
            reasons.append('both_finger_inner_edges_and_tips_required')
        if not isinstance(target,list) or len(target)!=2 or any(type(v) not in (int,float) or not math.isfinite(v) for v in target):
            reasons.append('explicit_contact_target_required')
        if not isinstance(geom.get('annotator_id'),str) or not geom.get('annotator_id'):
            reasons.append('annotation_provenance_missing')
        if geom.get('independent_review_recorded') is not True:
            reasons.append('independent_annotation_review_missing')
        if image and isinstance(geom.get('image_sha256'),str) and geom['image_sha256'] != sha256(image):
            reasons.append('annotation_image_mismatch')
        elif not image: reasons.append('annotation_image_unverified')
    if not isinstance(success,dict):
        reasons.append('success_evidence_invalid')
    else:
        success_file=artifact(success.get('record'),'success_record')
        if success.get('outcome') != 'object_lifted_and_retained': reasons.append('grasp_success_not_established')
        if success.get('same_object_and_trial') is not True: reasons.append('success_trial_not_bound')
        if success.get('record_format') == 'json' and success_file:
            try:
                loaded=json.loads(success_file.read_text())
                if loaded.get('object_lifted_and_retained') is not True:
                    reasons.append('success_record_does_not_verify_retention')
            except Exception: reasons.append('success_record_unreadable')
    if not isinstance(scope,dict) or not scope.get('camera_id') or not scope.get('object_id'):
        reasons.append('applicability_scope_missing')
    return {'qualified_for_reference_review':not reasons,'reasons':sorted(set(reasons)),
            'motion_authorized':False,'truth_authenticated':False,
            'note':'File hashes/schema linkage are not independent physical truth or review authentication.'}


def load_candidate(path):
    return json.loads(Path(path).read_text())
