"""Image-error proposal math only. No camera, ROS, servo publisher or policy arm.

Caller must supply BOTH object and grasp-target image features; never assumes
image center is grasp center. Pixel convergence != clearance/closure success.
"""
from dataclasses import dataclass
import math
import numpy as np


@dataclass(frozen=True)
class Observation:
    stamp: float
    error_xy_px: tuple
    reference_id: str
    target_visible: bool
    grasp_reference_valid: bool
    confidence: float


class ImageStepGate:
    def __init__(self, *, clock, max_age=.5, max_steps=4, max_step=2):
        if (type(max_age) not in (int, float) or not math.isfinite(max_age) or not 0 < max_age <= 2
                or type(max_steps) is not int or not 1 <= max_steps <= 20
                or type(max_step) is not int or not 1 <= max_step <= 3):
            raise ValueError('invalid visual budget/age limits')
        self.clock = clock
        self.max_age, self.max_steps, self.max_step = max_age, max_steps, max_step
        self.steps = 0
        self.hold_reason = None

    def _valid(self, obs):
        if self.hold_reason:
            raise RuntimeError('HOLD: ' + self.hold_reason)
        error = np.asarray(obs.error_xy_px, float)
        if (not math.isfinite(obs.stamp) or not 0 <= self.clock()-obs.stamp <= self.max_age
                or not obs.target_visible or not obs.grasp_reference_valid
                or not obs.reference_id or not math.isfinite(obs.confidence)
                or obs.confidence < .9 or error.shape != (2,)
                or not np.isfinite(error).all()):
            self.hold_reason = 'invalid_or_stale_visual_reference'
            raise ValueError(self.hold_reason)
        return error

    def propose(self, obs, jacobian, ids, *, model_reference_id):
        error = self._valid(obs)
        if self.steps >= self.max_steps:
            raise ValueError('visual step budget exhausted')
        if obs.reference_id != model_reference_id:
            raise ValueError('model/reference binding changed')
        if len(ids) != len(set(ids)) or any(type(i) is not int or i not in (3, 4, 5, 6) for i in ids):
            raise ValueError('upstream unique IDs only')
        J = np.asarray(jacobian, float)
        if J.shape != (2, len(ids)) or not np.isfinite(J).all():
            raise ValueError('invalid image-error Jacobian')
        s = np.linalg.svd(J, compute_uv=False)
        if len(s) != 2 or s[-1] < .05 or s[0]/s[-1] > 30:
            raise ValueError('unobservable or ill-conditioned model')
        delta = -J.T @ np.linalg.solve(J@J.T+.25*np.eye(2), error)
        if np.max(np.abs(delta)) > self.max_step:
            delta *= self.max_step/np.max(np.abs(delta))
        delta = np.rint(delta).astype(int)
        predicted = error+J@delta
        if not np.any(delta) or np.linalg.norm(predicted) >= np.linalg.norm(error):
            raise ValueError('no reducing quantized step; do not enlarge automatically')
        return {'deltas': {i: int(d) for i, d in zip(ids, delta) if d},
                'predicted_error_xy_px': predicted.tolist(), 'source_stamp': obs.stamp,
                'reference_id': obs.reference_id, 'execution_allowed': False,
                'descent_allowed': False, 'close_allowed': False}

    def assess(self, before, after, *, sent_monotonic):
        old = np.asarray(before.error_xy_px, float)
        if (old.shape != (2,) or not np.isfinite(old).all()
                or not before.target_visible or not before.grasp_reference_valid
                or not math.isfinite(before.stamp) or not math.isfinite(sent_monotonic)
                or sent_monotonic < before.stamp or sent_monotonic > self.clock()):
            self.hold_reason = 'invalid_before_or_command_timestamp'
            raise ValueError(self.hold_reason)
        new = self._valid(after)
        self.steps += 1
        if (after.stamp <= sent_monotonic or after.stamp <= before.stamp
                or after.reference_id != before.reference_id):
            self.hold_reason = 'old_image_or_reference_changed'
        elif np.linalg.norm(new) >= np.linalg.norm(old):
            self.hold_reason = 'visual_error_not_reduced'
        return {'improved': self.hold_reason is None, 'hold_reason': self.hold_reason,
                'automatic_return_allowed': False, 'grasp_ready': False}
