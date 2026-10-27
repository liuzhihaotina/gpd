"""Image-space Jacobian for the wrist camera: fit, use, adapt, quantise.

Model: pixel motion of the red silhouette centroid is linear in the bus-servo
pulse delta of one of ID3..ID6::

    [du, dv, ds] = J[axis] * dq_axis          J row in px/pulse

Two extensions that are 1-parameter and therefore identifiable with the data we
actually have:

* depth scaling    J_row *= s0 / s_ref      (s = sqrt(red pixel count) ~ 1/depth)
* online Broyden   J_row += alpha * (df - J dq) dq^T / |dq|^2

Both are rejected when the observation is not trustworthy (see
``update_is_trustworthy``). Everything here is pure logic: no ROS, no hardware.

Pulse quantisation is part of the interface, not an afterthought: the bus
servos have a minimum effective step of about 10 pulses, so a controller that
emits 3-pulse corrections is lying to itself.
"""
from __future__ import annotations

import math

import numpy as np

CONTROL_AXES = (3, 4, 5, 6)
FEATURES = ('u', 'v', 's')
MIN_EFFECTIVE_PULSE = 10
MAX_REL_UPDATE = 0.5          # Broyden may not move a row more than 50% at once
MIN_PULSE_FOR_UPDATE = 8      # smaller moves are inside the servo dead band
MIN_OBSERVED_MOTION_PX = 2.0  # below this the image cannot resolve the move
MAX_GAIN_FACTOR = 3.0         # reject updates whose prediction is off by >3x

# Deployed matrix, kept only as a baseline for evaluation:
# arm_visual_servo_external/src/human_direct/resident_servo_core.py
REFERENCE_JACOBIAN = {
    6: (2.98, -0.08, 0.04),
    5: (-0.24, 2.03, -0.52),
    3: (-0.05, 2.83, -0.26),
    4: (-0.21, -3.60, 0.77),
}


def quantise_pulses(dq, *, min_step: int = MIN_EFFECTIVE_PULSE):
    """Round every commanded delta to a multiple of ``min_step``, keeping sign.

    A nonzero request never collapses to zero just because it was small: it is
    promoted to one minimum step in the requested direction. That keeps the
    controller honest about the actuator resolution.
    """
    out = {}
    for axis, value in dq.items():
        if value == 0:
            out[axis] = 0
            continue
        # round half away from zero: 25 pulses at a 10-pulse step must become
        # 30, not 20 (Python's round() is banker's rounding)
        steps = int(math.floor(abs(float(value)) / min_step + 0.5))
        steps = max(1, steps)
        out[axis] = int(math.copysign(steps * min_step, float(value)))
    return out


class ImageJacobian:
    """Row-per-axis Jacobian with an optional depth scale and online update."""

    def __init__(self, rows: dict[int, tuple[float, float, float]],
                 s_ref: float = 100.0):
        if not rows:
            raise ValueError('rows must not be empty')
        if s_ref <= 0:
            raise ValueError('s_ref must be positive')
        self.rows = {int(a): np.array(v, dtype=float) for a, v in rows.items()}
        for axis, row in self.rows.items():
            if axis not in CONTROL_AXES:
                raise ValueError(f'axis {axis} is not controllable from image error')
            if row.shape != (len(FEATURES),):
                raise ValueError('each row needs du, dv, ds')
        self.s_ref = float(s_ref)
        self.updates = 0

    # -- construction -----------------------------------------------------
    @classmethod
    def from_samples(cls, samples, s_ref: float | None = None,
                     require_all_axes: bool = True) -> 'ImageJacobian':
        """Least-squares per-axis rows from single-axis ``Sample`` objects.

        ``require_all_axes=False`` is for tests and partial datasets: missing
        axes stay absent instead of being invented as zero rows.
        """
        usable = [s for s in samples if s.single_axis() in CONTROL_AXES]
        if not usable:
            raise ValueError('no single-axis samples')
        if s_ref is None:
            s_ref = float(np.mean([s.s0 for s in usable]))
        rows = {}
        for axis in CONTROL_AXES:
            axis_samples = [s for s in usable if s.single_axis() == axis]
            if not axis_samples:
                if require_all_axes:
                    raise ValueError(f'no single-axis samples for ID{axis}')
                continue
            dq = np.array([s.dq[axis] for s in axis_samples], dtype=float)
            denom = float(dq @ dq)
            if denom == 0.0:
                raise ValueError(f'zero motion for ID{axis}')
            rows[axis] = tuple(
                float(dq @ np.array([s.delta(f) for s in axis_samples], dtype=float)) / denom
                for f in FEATURES)
        return cls(rows, s_ref=s_ref)

    @classmethod
    def reference(cls, s_ref: float = 100.0) -> 'ImageJacobian':
        return cls(REFERENCE_JACOBIAN, s_ref=s_ref)

    # -- use --------------------------------------------------------------
    def matrix(self, axes=None) -> np.ndarray:
        axes = tuple(CONTROL_AXES if axes is None else axes)
        return np.array([self.rows[a] for a in axes])

    def predict(self, dq, *, s0: float | None = None) -> np.ndarray:
        """Predicted [du, dv, ds] for a pulse dict, optionally depth-scaled."""
        scale = 1.0 if s0 is None else float(s0) / self.s_ref
        total = np.zeros(len(FEATURES))
        for axis, row in self.rows.items():
            total += scale * row * float(dq.get(axis, 0))
        return total

    def row_error(self, observed: np.ndarray, dq) -> np.ndarray:
        return np.asarray(observed, dtype=float) - self.predict(dq)

    def dls_step(self, error_px, tolerance, *, axes=None, gain: float = 0.6,
                 damping: float = 0.1, max_step: float = 15.0,
                 s0: float | None = None, quantise: bool = True,
                 min_step: int = MIN_EFFECTIVE_PULSE) -> dict[int, int]:
        """Damped least squares step in pulses, per-axis clamped.

        ``error_px`` is (observed - goal) in pixels for u, v (and s if given).
        Sign convention: the returned deltas should reduce that error.
        """
        axes = tuple(CONTROL_AXES if axes is None else axes)
        error = np.asarray(error_px, dtype=float)
        tol = np.asarray(tolerance, dtype=float)
        if error.shape != (len(FEATURES),) or tol.shape != (len(FEATURES),):
            raise ValueError('error and tolerance need du, dv, ds entries')
        scale = 1.0 if s0 is None else float(s0) / self.s_ref
        # df = J dq with J shaped (features, axes); features = 3, axes may be 4,
        # so the damped form is dq = -gain * J^T (J J^T + mu^2 I)^-1 e.
        j = (self.matrix(axes) * scale).T                # (features, axes)
        jn = j / tol[:, None]                            # feature-scaled rows
        e = error / tol
        inner = jn @ jn.T + (damping ** 2) * np.eye(j.shape[0])
        dq = -gain * jn.T @ np.linalg.solve(inner, e)    # (n_axes,)
        dq = np.clip(dq, -max_step, max_step)
        raw = {axis: float(dq[i]) for i, axis in enumerate(axes)}
        if not quantise:
            return raw
        return quantise_pulses(raw, min_step=min_step)

    # -- adapt ------------------------------------------------------------
    def update_is_trustworthy(self, dq, observed, *, s0: float | None = None) -> tuple[bool, str]:
        """Gate for Broyden updates.

        Rejects: too-small commanded pulse (servo dead band), too-small image
        motion (unresolvable), and observations that are wild relative to the
        prediction (occlusion, block leaving the frame, wrong detection).
        """
        if not isinstance(dq, dict) or not dq:
            return False, 'no_action'
        magnitudes = [abs(float(v)) for a, v in dq.items() if a in CONTROL_AXES]
        if max(magnitudes, default=0.0) < MIN_PULSE_FOR_UPDATE:
            return False, 'pulse_below_dead_band'
        observed = np.asarray(observed, dtype=float)
        if not np.all(np.isfinite(observed)):
            return False, 'non_finite_observation'
        if float(np.max(np.abs(observed[:2]))) < MIN_OBSERVED_MOTION_PX:
            return False, 'motion_unresolvable'
        predicted = self.predict(dq, s0=s0)
        # The prediction may be wrong by a factor (depth change, dead band), but
        # a factor-of-3 miss means the observation is not about this action:
        # occlusion, block leaving the frame, or a different red component.
        for i in range(2):
            if abs(observed[i]) >= MIN_OBSERVED_MOTION_PX:
                ratio = float(predicted[i]) / float(observed[i])
                if ratio <= 0.0 or ratio < 1.0 / MAX_GAIN_FACTOR or ratio > MAX_GAIN_FACTOR:
                    return False, 'gain_factor_out_of_range'
        return True, 'ok'

    def update(self, dq, observed, *, s0: float | None = None,
               alpha: float = 0.3) -> dict:
        """One Broyden step; returns a report instead of silently mutating."""
        ok, reason = self.update_is_trustworthy(dq, observed, s0=s0)
        if not ok:
            return {'applied': False, 'reason': reason, 'updates': self.updates}
        scale = 1.0 if s0 is None else float(s0) / self.s_ref
        observed = np.asarray(observed, dtype=float)
        if observed.shape == (2,):
            # only u, v observed: keep the s row untouched for this update
            observed = np.array([observed[0], observed[1], 0.0])
            mask = np.array([1.0, 1.0, 0.0])
        elif observed.shape == (3,):
            mask = np.ones(3)
        else:
            return {'applied': False, 'reason': 'bad_observation_shape',
                    'updates': self.updates}
        changed = {}
        for axis in CONTROL_AXES:
            pulse = float(dq.get(axis, 0))
            if pulse == 0:
                continue
            row = self.rows[axis]
            gain_now = scale * row * pulse
            residual = (observed - gain_now) * mask
            norm2 = scale * scale * pulse * pulse
            delta = alpha * residual * (scale * pulse) / norm2
            limit = MAX_REL_UPDATE * float(np.linalg.norm(row))
            norm = float(np.linalg.norm(delta))
            if norm > limit and norm > 0:
                delta = delta * (limit / norm)
            self.rows[axis] = row + delta
            changed[str(axis)] = [round(float(v), 4) for v in delta]
        self.updates += 1
        return {'applied': True, 'reason': 'ok', 'updates': self.updates,
                'delta_rows': changed, 's_scale': round(scale, 4)}

    # -- reporting --------------------------------------------------------
    def as_dict(self) -> dict:
        return {'s_ref': self.s_ref, 'updates': self.updates,
                'rows': {str(a): [round(float(v), 4) for v in row]
                         for a, row in sorted(self.rows.items())}}


def evaluate_on_moves(jacobian: ImageJacobian, moves, *, s0: float | None = None,
                      depth_scaled: bool = False) -> dict:
    """Score a Jacobian on moves it was not fitted on (e.g. multi-axis moves).

    Each move's delta is predicted from the full pulse dict, so this tests the
    actual controller use case rather than one axis in isolation. With
    ``depth_scaled`` each move uses its own ``s0`` against ``jacobian.s_ref``.
    """
    rows = []
    for move in moves:
        scale_s = move.s0 if depth_scaled else s0
        predicted = jacobian.predict(move.dq, s0=scale_s)
        observed = np.array([move.du, move.dv])
        rows.append({
            'run_id': move.run_id,
            'pulses': {str(a): move.dq[a] for a in CONTROL_AXES},
            'observed': [round(float(v), 3) for v in observed],
            'predicted': [round(float(v), 3) for v in predicted[:2]],
            'residual': [round(float(v), 3) for v in (observed - predicted[:2])],
        })
    if not rows:
        return {'n': 0}
    residual = np.array([r['residual'] for r in rows])
    return {
        'n': len(rows),
        'rms_px': round(float(np.sqrt((residual ** 2).mean())), 4),
        'mae_px': round(float(np.abs(residual).mean()), 4),
        'max_abs_px': round(float(np.abs(residual).max()), 4),
        'rows': rows,
    }
