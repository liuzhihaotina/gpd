"""RGB candidate detector and explicit grasp-reference binding; no robot I/O.

Red silhouette center is NOT verified top-face or gripper contact center.
Replay frames never receive live timestamps or a motion-valid reference.
"""
from dataclasses import dataclass
import hashlib
import math
import numpy as np
from arm_visual_servo_external.vision.visual_gate import Observation


@dataclass(frozen=True)
class ImageFeatures:
    frame_id: str
    image_sha256: str
    captured_monotonic: float | None
    received_monotonic: float | None
    shape_hw: tuple
    center_xy_px: tuple | None
    bbox_xyxy_px: tuple | None
    component_pixels: int
    touches_border: bool
    ambiguous_components: bool
    object_visible: bool
    reasons: tuple
    source: str
    center_definition: str = 'red_silhouette_centroid_not_verified_top_center'


def detect_red(rgb, *, frame_id, captured_monotonic=None,
               received_monotonic=None, source='offline_replay', min_pixels=200):
    a = np.asarray(rgb)
    if a.dtype != np.uint8 or a.ndim != 3 or a.shape[2] != 3:
        raise ValueError('uint8 RGB HxWx3 required; not BGR')
    if not isinstance(frame_id, str) or not frame_id:
        raise ValueError('unique frame identifier required')
    if type(min_pixels) is not int or min_pixels < 1:
        raise ValueError('positive pixel threshold')
    if source not in ('offline_replay', 'live_monotonic'):
        raise ValueError('unknown source/clock domain')
    if source == 'offline_replay':
        if captured_monotonic is not None or received_monotonic is not None:
            raise ValueError('replay cannot be relabeled with fresh live timestamps')
    elif (captured_monotonic is None or received_monotonic is None
          or not math.isfinite(captured_monotonic) or not math.isfinite(received_monotonic)
          or captured_monotonic > received_monotonic):
        raise ValueError('capture and receive timestamps in same monotonic clock required')
    r, g, b = a.astype(float).transpose(2, 0, 1)
    mask = (r > 90) & (r > 1.35*g) & (r > 1.35*b) & (r-g > 25)
    h, w = mask.shape
    seen = np.zeros((h, w), bool)
    groups = []
    for y, x in zip(*np.where(mask)):
        if seen[y, x]:
            continue
        stack = [(int(y), int(x))]; seen[y, x] = True; group = []
        while stack:
            yy, xx = stack.pop(); group.append((yy, xx))
            for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                ny, nx = yy+dy, xx+dx
                if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not seen[ny, nx]:
                    seen[ny, nx] = True; stack.append((ny, nx))
        groups.append(group)
    groups.sort(key=len, reverse=True)
    count = len(groups[0]) if groups else 0
    ambiguous = len(groups) > 1 and len(groups[1]) >= max(min_pixels, .5*count)
    center = box = None; border = False; reasons = []
    if count:
        coords = np.array(groups[0]); yy, xx = coords.T
        center = (float(xx.mean()), float(yy.mean()))
        box = (int(xx.min()), int(yy.min()), int(xx.max()+1), int(yy.max()+1))
        border = box[0] <= 2 or box[1] <= 2 or box[2] >= w-2 or box[3] >= h-2
    if count < min_pixels: reasons.append('insufficient_red_component')
    if border: reasons.append('object_at_image_border')
    if ambiguous: reasons.append('ambiguous_red_instances')
    return ImageFeatures(frame_id, hashlib.sha256(a.tobytes()).hexdigest(),
        captured_monotonic, received_monotonic, (h, w), center, box, count,
        border, ambiguous, not reasons, tuple(reasons), source)


@dataclass(frozen=True)
class GraspReference:
    reference_id: str
    source_image_sha256: str
    target_xy_px: tuple
    image_shape_hw: tuple
    # Current implementation supports exact physical-pose binding only. A
    # varying projected reference requires a separately verified model.
    measured_pulses_id6_to_id1: tuple
    pose_tolerance_units: int
    contact_alignment_reviewed: bool = False
    # Result produced by grasp_reference_qualification.py; only structural
    # screening. Does not authenticate annotation or authorize motion.
    evidence_audit: dict | None = None


def bind_reference(features, reference, snapshot, *, clock):
    """Return HOLD reasons unless explicit external reference evidence matches.

    This function checks supplied metadata, not truth of a review assertion.
    Never creates reference from current object center or defaults image center.
    """
    reasons = list(features.reasons)
    if features.source != 'live_monotonic': reasons.append('offline_frame_not_live')
    now = clock()
    if (features.captured_monotonic is None or features.received_monotonic is None
            or not 0 <= now-features.captured_monotonic <= .5
            or not 0 <= now-features.received_monotonic <= .5):
        reasons.append('image_time_invalid_or_stale')
    if snapshot is None:
        reasons.append('missing_measured_pose')
    elif (len(snapshot.samples) != 6 or set(snapshot.values()) != set(range(1, 7))
            or not math.isfinite(snapshot.started_monotonic)
            or not math.isfinite(snapshot.finished_monotonic)
            or not 0 <= snapshot.finished_monotonic-snapshot.started_monotonic <= .8
            or snapshot.finished_monotonic > now
            or any(s.source != 'matching_hardware_reply' or type(s.value) is not int
                   or not 0 <= s.value <= 1000
                   or not math.isfinite(s.sent_monotonic) or not math.isfinite(s.received_monotonic)
                   or not snapshot.started_monotonic <= s.sent_monotonic < s.received_monotonic <= snapshot.finished_monotonic
                   or not 0 <= now-s.received_monotonic <= .8 for s in snapshot.samples)):
        reasons.append('measured_pose_invalid_or_stale')
    if reference is None:
        reasons.append('missing_grasp_reference')
    else:
        valid_hash = (isinstance(reference.source_image_sha256, str)
                      and len(reference.source_image_sha256) == 64
                      and all(c in '0123456789abcdef' for c in reference.source_image_sha256))
        target = np.asarray(reference.target_xy_px, float)
        if (reference.evidence_audit is None
                or reference.evidence_audit.get('qualified_for_reference_review') is not True
                or reference.evidence_audit.get('motion_authorized') is not False):
            reasons.append('reference_evidence_schema_not_qualified')
        if (not reference.reference_id or not valid_hash or reference.contact_alignment_reviewed is not True
                or tuple(reference.image_shape_hw) != features.shape_hw
                or target.shape != (2,) or not np.isfinite(target).all()
                or not 0 <= target[0] < features.shape_hw[1]
                or not 0 <= target[1] < features.shape_hw[0]):
            reasons.append('grasp_reference_evidence_invalid')
        if (type(reference.pose_tolerance_units) is not int or not 0 <= reference.pose_tolerance_units <= 3
                or len(reference.measured_pulses_id6_to_id1) != 6
                or any(type(v) is not int or not 0 <= v <= 1000 for v in reference.measured_pulses_id6_to_id1)):
            reasons.append('reference_pose_definition_invalid')
        elif snapshot is None or set(snapshot.values()) != set(range(1, 7)):
            reasons.append('missing_measured_pose')
        elif any(abs(snapshot.values()[i]-v) > reference.pose_tolerance_units
                 for i, v in zip((6, 5, 4, 3, 2, 1), reference.measured_pulses_id6_to_id1)):
            reasons.append('reference_pose_binding_changed')
    if reasons:
        return None, sorted(set(reasons))
    error = np.asarray(features.center_xy_px)-np.asarray(reference.target_xy_px)
    return Observation(features.captured_monotonic, tuple(error), reference.reference_id,
                       True, True, 1.), []  # metadata gate, not calibrated probability
