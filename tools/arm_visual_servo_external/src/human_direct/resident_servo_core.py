#!/usr/bin/env python3
"""Pure logic for the resident visual-servo node (no ROS, no IO).

Features (image x right, y down):
  u, v : red-block silhouette centroid, px
  s    : sqrt(red pixel count), px  -- grows as the camera approaches

Only ``DEFAULT_CONTROL_FEATURES`` (u, v by default) are servoed. ``s`` is still
computed, reported and used by the Broyden observation, but it does not drive
the joints: with the A0 refit the ds column is weak and nearly collinear with
dv, so a joint (u, v, s) solution needs 600+ pulses. Depth/approach is handled
by the outer loop in dual_camera_grasp.py.

Control law (damped least squares, multi-axis at once):
  e  = (f - f*) / tol                     normalised feature error
  dq = -gain * Jn^T (Jn Jn^T + mu^2 I)^-1 e,  Jn = J / tol (row scaled)
then per-axis clamp.  Axes are restricted to ALLOWED_AXES; gripper (ID1) and
wrist roll (ID2) can never be commanded from here.

Everything is deterministic and offline-testable; the ROS node only does IO.
"""
import math

import numpy as np

ALLOWED_AXES = (3, 4, 5, 6)
FORBIDDEN_AXES = (1, 2)
FEATURES = ('u', 'v', 's')
# A0 (2026-10-27): s is reported but not servoed by default. Reason, measured:
# the refitted ds column is weak (0.24-0.42 px/pulse) and nearly collinear with
# dv, so a joint (u, v, s) solution needs 600+ pulses -- outside the excursion
# guard. Approach/depth is handled by the outer loop in dual_camera_grasp.py.
DEFAULT_CONTROL_FEATURES = ('u', 'v')
# Below this, a step cannot be trusted to move the bus servo: commanding it and
# then waiting for arrival ends in hw_arrival_timeout (observed on hardware
# 2026-10-27 at 2 pulses). Such a state is reported as converged/subpulse_limit
# instead of pretending a finer step is available.
DEFAULT_MIN_EFFECTIVE_PULSE = 3.0

# d(u, v, s) / d(hardware pulse).
#
# A1 refit (2026-10-27, on-robot probe sweep, 37 single-axis moves: ID3 12,
# ID4 8, ID5 9, ID6 8). Two distance cells, two pulse magnitudes, both signs.
# Leave-one-out residuals (u/v, px): ID3 0.69/2.08, ID4 0.85/5.68,
# ID5 0.76/1.82, ID6 3.21/2.31.
# Applicability domain: s0 = sqrt(red pixel count) in [70, 89], s_ref 79.8,
# pose mean [q3,q4,q5,q6] = [112.8, 825.9, 593.1, 495.4] with +/-20 pulse
# excursion. Outside it, rely on the Broyden update (enabled in the node).
#
# Depth scaling matters on ID6/u specifically: constant 3.21 px vs scaled
# 1.19 px LOO. It is not enabled here because it degrades ID3/v; the online
# update covers the gap for now.
DEFAULT_JACOBIAN = {
    6: (1.731, 0.057, 0.041),
    5: (-0.038, 1.216, -0.174),
    3: (0.041, 2.305, -0.053),
    4: (0.049, -2.322, 0.281),
}
JACOBIAN_PROVENANCE = {
    'source': 'tools/pure_vision_grasp data/a1_probe_20261027 (2026-10-27 on-robot sweep)',
    'fit_samples': 37,
    's_ref': 79.8,
    's0_range': (69.7, 89.1),
    'holdout_loo_rms_px': {'ID3': 2.08, 'ID4': 5.68, 'ID5': 1.82, 'ID6': 3.21},
}
# Superseded matrices, kept for A/B comparison only.
# A0 fit from the 2026-10-25 archive (24 single-axis moves, s_ref 90.5):
#   6:(1.558,-0.464,-0.035) 5:(0.260,1.040,-0.232) 3:(0.105,2.277,-0.417) 4:(-0.256,-2.452,0.348)
# First deployed matrix (11 samples, single pose, s ~103..141):
#   6:(2.98,-0.08,0.04) 5:(-0.24,2.03,-0.52) 3:(-0.05,2.83,-0.26) 4:(-0.21,-3.60,0.77)
LEGACY_JACOBIAN = {
    6: (2.98, -0.08, 0.04),
    5: (-0.24, 2.03, -0.52),
    3: (-0.05, 2.83, -0.26),
    4: (-0.21, -3.60, 0.77),
}
# Block features at the end of the approach that led to GRASP_CONFIRMED in the
# same run (step 11).  Prefer `teach` on the real setup.
DEFAULT_GOAL = {'u': 297.0, 'v': 108.0, 's': 140.6}
DEFAULT_TOLERANCE = {'u': 10.0, 'v': 12.0, 's': 3.0}


# --------------------------------------------------------------------------
# detection
# --------------------------------------------------------------------------
def red_mask(rgb):
    """Same thresholds as capture_red_block_rgb.locate_red."""
    r, g, b = (rgb[:, :, c].astype(np.int32) for c in range(3))
    return (r > 90) & (r * 100 > 135 * g) & (r * 100 > 135 * b) & (r - g > 25)


def _components(mask):
    """Two largest 4-connected components as (ys, xs); pure numpy/python."""
    height, width = mask.shape
    seen = np.zeros(mask.shape, dtype=bool)
    out = []
    for row, col in zip(*np.nonzero(mask)):
        if seen[row, col]:
            continue
        stack = [(int(row), int(col))]
        seen[row, col] = True
        ys, xs = [], []
        while stack:
            y, x = stack.pop()
            ys.append(y)
            xs.append(x)
            for yy, xx in ((y - 1, x), (y + 1, x), (y, x - 1), (y, x + 1)):
                if 0 <= yy < height and 0 <= xx < width and mask[yy, xx] and not seen[yy, xx]:
                    seen[yy, xx] = True
                    stack.append((yy, xx))
        out.append((np.asarray(ys), np.asarray(xs)))
    out.sort(key=lambda item: len(item[0]), reverse=True)
    return out[:2]


def detect_block(rgb, *, min_pixels=200, stride=2):
    """Largest red component on a strided grid; returns features in full-res px."""
    if (not isinstance(rgb, np.ndarray) or rgb.dtype != np.uint8 or rgb.ndim != 3
            or rgb.shape[2] != 3 or stride not in (1, 2, 4)):
        raise ValueError('uint8_rgb_and_stride_1_2_4_required')
    height, width = rgb.shape[:2]
    small = rgb[::stride, ::stride]
    groups = _components(red_mask(small))
    area = stride * stride
    min_small = max(1, min_pixels // area)
    if not groups or len(groups[0][0]) < min_small:
        return {'status': 'HOLD', 'reasons': ['red_block_not_found'],
                'pixels': (len(groups[0][0]) * area if groups else 0)}
    reasons = []
    if len(groups) > 1 and len(groups[1][0]) >= max(min_small, len(groups[0][0]) * .5):
        reasons.append('multiple_large_red_regions')
    ys = groups[0][0] * stride
    xs = groups[0][1] * stride
    xmin, xmax, ymin, ymax = int(xs.min()), int(xs.max()), int(ys.min()), int(ys.max())
    margin = 2 + stride
    # Allow bottom edge to touch/exceed the frame (grasp requires downward motion),
    # but require top and left/right edges to be fully visible.
    if xmin <= margin or xmax >= width - 1 - margin or ymin <= margin:
        reasons.append('red_region_clipped_by_image_border')
    pixels = len(xs) * area
    return {
        'status': 'HOLD' if reasons else 'OK',
        'reasons': reasons,
        'u': float(xs.mean()) + (stride - 1) / 2.0,
        'v': float(ys.mean()) + (stride - 1) / 2.0,
        's': math.sqrt(pixels),
        'pixels': pixels,
        'bbox_xyxy': [xmin, ymin, xmax + stride - 1, ymax + stride - 1],
        'definition': 'silhouette centroid / sqrt(area); proxy, not grasp geometry',
    }


# --------------------------------------------------------------------------
# control law
# --------------------------------------------------------------------------
def jacobian_matrix(axes, table=None):
    table = DEFAULT_JACOBIAN if table is None else table
    for axis in axes:
        if axis not in ALLOWED_AXES:
            raise ValueError(f'axis_{axis}_not_allowed')
    return np.array([[float(table[axis][row]) for axis in axes] for row in range(3)])


def feature_error(features, goal, tolerance, names=None):
    names = FEATURES if names is None else names
    return np.array([(features[name] - goal[name]) / tolerance[name] for name in names])


def dls_step(jacobian, error_norm, tolerance, *, gain=0.6, damping=0.1, max_step=15.0,
             feature_names=None):
    """Joint increment (float pulses) for normalised error; per-axis clamped."""
    names = FEATURES if feature_names is None else feature_names
    tol = np.array([tolerance[name] for name in names])
    jn = jacobian / tol[:, None]
    inner = jn @ jn.T + (damping ** 2) * np.eye(jn.shape[0])
    dq = -gain * jn.T @ np.linalg.solve(inner, error_norm)
    return np.clip(dq, -max_step, max_step)


def broyden_update(jacobian, dq_hw, df, *, alpha=0.3, min_norm=4.0, max_rel_change=0.5):
    """Rank-one update from measured hardware motion; rejects untrusted steps."""
    updated, applied, _ = broyden_update_gated(
        jacobian, dq_hw, df, alpha=alpha, min_norm=min_norm,
        max_rel_change=max_rel_change)
    return updated, applied


def broyden_update_gated(jacobian, dq_hw, df, *, alpha=0.3, min_norm=4.0,
                         max_rel_change=0.5, min_motion_px=2.0,
                         max_gain_factor=3.0):
    """Broyden with a trust gate; returns (jacobian, applied, reason).

    Rejects three failure modes seen on the real robot: a command too small to
    resolve, an image that did not move (occlusion, wrong red component), and
    an observation that misses the prediction by more than ``max_gain_factor``
    (which is what poisons the matrix after a stall).
    """
    dq_hw = np.asarray(dq_hw, dtype=float)
    df = np.asarray(df, dtype=float)
    norm2 = float(dq_hw @ dq_hw)
    if norm2 < min_norm ** 2:
        return jacobian, False, 'pulse_below_dead_band'
    if not (np.all(np.isfinite(df)) and np.all(np.isfinite(dq_hw))):
        return jacobian, False, 'non_finite_observation'
    observed = df[:2] if df.shape[0] >= 2 else df
    if float(np.max(np.abs(observed))) < min_motion_px:
        return jacobian, False, 'motion_unresolvable'
    predicted = jacobian @ dq_hw
    for index in range(observed.shape[0]):
        if abs(observed[index]) < min_motion_px:
            continue
        ratio = float(predicted[index]) / float(observed[index])
        if ratio <= 0.0 or ratio < 1.0 / max_gain_factor or ratio > max_gain_factor:
            return jacobian, False, 'gain_factor_out_of_range'
    update = alpha * np.outer(df - jacobian @ dq_hw, dq_hw) / norm2
    scale = np.linalg.norm(jacobian) or 1.0
    if np.linalg.norm(update) > max_rel_change * scale:
        return jacobian, False, 'update_too_large'
    return jacobian + update, True, 'ok'


# --------------------------------------------------------------------------
# controller state (pure; the node feeds it observations)
# --------------------------------------------------------------------------
class Controller:
    """One instance per `start`.  Call observe() once per fresh image + hw read."""

    def __init__(self, axes, start_hw, *, goal=None, tolerance=None, jacobian=None,
                 gain=0.6, damping=0.1, max_step=15.0, max_excursion=80,
                 max_lead=30, lag_cycles=3, max_cycles=60, converge_cycles=2,
                 diverge_cycles=3, broyden=False, pulse_bounds=(0, 1000), dry_run=True,
                 control_features=None, min_effective_pulse=None):
        axes = tuple(int(a) for a in axes)
        if not axes or any(a not in ALLOWED_AXES for a in axes) or len(set(axes)) != len(axes):
            raise ValueError('axes_must_be_unique_subset_of_3_4_5_6')
        for axis in axes:
            if type(start_hw.get(axis)) is not int:
                raise ValueError(f'start_hw_missing_axis_{axis}')
        control_features = tuple(DEFAULT_CONTROL_FEATURES if control_features is None
                                 else control_features)
        if not control_features or any(f not in FEATURES for f in control_features):
            raise ValueError('control_features_must_be_subset_of_u_v_s')
        self.axes = axes
        self.min_effective_pulse = float(DEFAULT_MIN_EFFECTIVE_PULSE
                                         if min_effective_pulse is None
                                         else min_effective_pulse)
        if self.min_effective_pulse < 0:
            raise ValueError('min_effective_pulse_must_be_non_negative')
        self.control_features = control_features
        self.control_rows = [FEATURES.index(f) for f in control_features]
        self.goal = dict(DEFAULT_GOAL if goal is None else goal)
        self.tol = dict(DEFAULT_TOLERANCE if tolerance is None else tolerance)
        self.J = jacobian_matrix(axes) if jacobian is None else np.array(jacobian, dtype=float)
        self.gain, self.damping, self.max_step = gain, damping, max_step
        self.max_excursion, self.max_lead, self.lag_cycles = max_excursion, max_lead, lag_cycles
        self.max_cycles, self.converge_cycles, self.diverge_cycles = max_cycles, converge_cycles, diverge_cycles
        self.broyden = broyden
        self.dry_run = bool(dry_run)
        self.bounds = pulse_bounds
        self.start_hw = {a: start_hw[a] for a in axes}
        self.cmd = {a: float(start_hw[a]) for a in axes}
        self.sent = {a: start_hw[a] for a in axes}
        self.lag = {a: 0 for a in axes}
        self.cycle = 0
        self.ok_streak = 0
        self.grow_streak = 0
        self.last_norm = None
        self.last = None  # (features, hw)

    def _hold(self, reason, **extra):
        extra.setdefault('cycle', self.cycle)
        return dict(action='hold', reason=reason, **extra)

    def observe(self, features, hw):
        """features: dict u,v,s (status OK).  hw: {axis: int} fresh readback."""
        self.cycle += 1
        for axis in self.axes:
            if type(hw.get(axis)) is not int:
                return self._hold('hw_axis_missing', axis=axis)
            if abs(hw[axis] - self.start_hw[axis]) > self.max_excursion:
                return self._hold('excursion_exceeded', axis=axis, hw=hw[axis],
                                  start=self.start_hw[axis])
        error = feature_error(features, self.goal, self.tol, self.control_features)
        norm = float(np.max(np.abs(error)))
        info = {'cycle': self.cycle, 'error_norm': [round(float(x), 3) for x in error],
                'max_norm': round(norm, 3)}

        if self.broyden and self.last is not None:
            dq_hw = [hw[a] - self.last[1][a] for a in self.axes]
            df = [features[n] - self.last[0][n] for n in FEATURES]
            self.J, info['broyden_applied'], info['broyden_reason'] = broyden_update_gated(
                self.J, dq_hw, df)
        self.last = ({n: float(features[n]) for n in FEATURES}, {a: hw[a] for a in self.axes})

        if norm <= 1.0:
            self.ok_streak += 1
            if self.ok_streak >= self.converge_cycles:
                return dict(action='converged', **info)
            return dict(action='wait', **info)
        self.ok_streak = 0

        if self.last_norm is not None and norm > self.last_norm + 0.05:
            self.grow_streak += 1
        else:
            self.grow_streak = 0
        self.last_norm = norm
        if self.grow_streak >= self.diverge_cycles:
            return self._hold('error_diverging', **info)
        if self.cycle > self.max_cycles:
            return self._hold('max_cycles', **info)

        dq = dls_step(self.J[self.control_rows], error, self.tol, gain=self.gain,
                      damping=self.damping, max_step=self.max_step,
                      feature_names=self.control_features)
        info['dq'] = {a: round(float(dq[i]), 2) for i, a in enumerate(self.axes)}
        if self.min_effective_pulse > 0 and \
                float(np.max(np.abs(dq))) < self.min_effective_pulse:
            # closest achievable given the actuator resolution; do not command it
            info['reason'] = 'subpulse_limit'
            info['min_effective_pulse'] = self.min_effective_pulse
            return dict(action='converged', **info)
        if self.dry_run:
            # nothing is sent: plan from the measured pose, keep no command state
            proposal = {a: int(round(hw[a] + float(dq[i]))) for i, a in enumerate(self.axes)}
            return dict(action='dry_run', proposal=proposal, **info)
        targets = {}
        for index, axis in enumerate(self.axes):
            lead = self.cmd[axis] - hw[axis]
            step = float(dq[index])
            # anti-windup: do not push further in the direction the axis is already lagging
            if abs(lead) > self.max_lead and step * lead > 0:
                self.lag[axis] += 1
                step = 0.0
            else:
                self.lag[axis] = 0
            if self.lag[axis] >= self.lag_cycles:
                return self._hold('axis_not_following', axis=axis, lead=round(lead, 1), **info)
            new_cmd = self.cmd[axis] + step
            target = int(round(new_cmd))
            if not self.bounds[0] <= target <= self.bounds[1]:
                return self._hold('command_outside_bounds', axis=axis, target=target, **info)
            if abs(target - self.start_hw[axis]) > self.max_excursion:
                return self._hold('command_excursion_exceeded', axis=axis, target=target, **info)
            self.cmd[axis] = new_cmd
            if target != self.sent[axis]:
                targets[axis] = target
        if not targets:
            return dict(action='wait', **info)
        self.sent.update(targets)
        return dict(action='move', targets=targets, **info)
