"""Offline/live RGB gripper-proxy feature extraction; no robot I/O.

Dark bottom blobs are only candidates. A clipped or ambiguous candidate cannot
become a grasp target. Object-to-proxy error is useful for tracking diagnosis,
not proof of contact-center alignment.
"""
from dataclasses import dataclass
import hashlib
import math
import numpy as np
from arm_visual_servo_external.vision.image_observation import ImageFeatures


@dataclass(frozen=True)
class DarkComponent:
    bbox_xyxy_px: tuple
    center_xy_px: tuple
    pixels: int
    touches_border: bool


@dataclass(frozen=True)
class GripperFeatures:
    frame_id: str
    image_sha256: str
    shape_hw: tuple
    candidates: tuple
    left: DarkComponent | None
    right: DarkComponent | None
    center_xy_px: tuple | None
    proxy_visible: bool
    complete_visible: bool
    reasons: tuple
    source: str
    feature_definition: str = 'dark_bottom_components_gripper_proxy_not_contact_geometry'


def _components(mask, min_pixels):
    h, w = mask.shape
    seen = np.zeros((h, w), bool)
    out = []
    for y, x in zip(*np.where(mask)):
        if seen[y, x]: continue
        stack = [(int(y), int(x))]; seen[y, x] = True; group = []
        while stack:
            yy, xx = stack.pop(); group.append((yy, xx))
            for dy, dx in ((1,0),(-1,0),(0,1),(0,-1)):
                ny, nx = yy+dy, xx+dx
                if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not seen[ny, nx]:
                    seen[ny, nx] = True; stack.append((ny, nx))
        if len(group) < min_pixels: continue
        q = np.asarray(group); yy, xx = q.T
        box = (int(xx.min()), int(yy.min()), int(xx.max()+1), int(yy.max()+1))
        out.append(DarkComponent(box, (float(xx.mean()), float(yy.mean())), len(group),
                                 box[0] <= 2 or box[1] <= 2 or box[2] >= w-2 or box[3] >= h-2))
    return tuple(sorted(out, key=lambda c: c.pixels, reverse=True))


def detect_gripper(rgb, *, frame_id, source='offline_replay', min_pixels=80,
                   bottom_fraction=.78):
    a = np.asarray(rgb)
    if a.dtype != np.uint8 or a.ndim != 3 or a.shape[2] != 3:
        raise ValueError('uint8 RGB HxWx3 required; not BGR')
    if not isinstance(frame_id, str) or not frame_id: raise ValueError('frame id required')
    if source not in ('offline_replay', 'live_monotonic'): raise ValueError('unknown source')
    if type(min_pixels) is not int or min_pixels < 1: raise ValueError('positive threshold')
    if not math.isfinite(bottom_fraction) or not .4 <= bottom_fraction < .9: raise ValueError('bottom fraction')
    h, w = a.shape[:2]
    gray = a.astype(float).mean(axis=2)
    chroma = a.astype(float).max(axis=2)-a.astype(float).min(axis=2)
    mask = (gray < 68) & (chroma < 58)
    mask[:int(h*bottom_fraction)] = False
    candidates = _components(mask, min_pixels)
    reasons = []
    bottom = tuple(c for c in candidates if c.center_xy_px[1] >= h*bottom_fraction)
    if len(bottom) < 2: reasons.append('fewer_than_two_gripper_candidates')
    elif len(bottom) > 2: reasons.append('ambiguous_gripper_candidates')
    left = right = None
    if len(bottom) == 2:
        left, right = sorted(bottom, key=lambda c: c.center_xy_px[0])
        if left.center_xy_px[0] >= right.center_xy_px[0] - .1*w:
            reasons.append('gripper_candidates_not_separated')
        if abs(left.center_xy_px[1]-right.center_xy_px[1]) > .2*h:
            reasons.append('gripper_candidate_height_mismatch')
    proxy_visible = left is not None and right is not None and not reasons
    if left is not None and right is not None and (left.touches_border or right.touches_border):
        reasons.append('gripper_proxy_clipped_at_image_border')
    center = None
    if proxy_visible:
        center = ((left.center_xy_px[0]+right.center_xy_px[0])/2,
                  (left.center_xy_px[1]+right.center_xy_px[1])/2)
    complete_visible = proxy_visible and not left.touches_border and not right.touches_border
    return GripperFeatures(frame_id, hashlib.sha256(a.tobytes()).hexdigest(), (h,w),
                           candidates, left, right, center, proxy_visible, complete_visible,
                           tuple(reasons), source)


def object_to_gripper_proxy_error(object_features: ImageFeatures, gripper: GripperFeatures):

    """Return tracking error only; never labels it a grasp/contact error."""
    if not object_features.object_visible or object_features.center_xy_px is None:
        raise ValueError('object feature unavailable')
    if not gripper.proxy_visible or gripper.center_xy_px is None:
        raise ValueError('gripper tracking proxy unavailable')
    if object_features.frame_id != gripper.frame_id or object_features.image_sha256 != gripper.image_sha256:
        raise ValueError('object/gripper frame mismatch')
    return tuple(float(a-b) for a,b in zip(object_features.center_xy_px, gripper.center_xy_px))
