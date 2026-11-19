"""Analytic top-down grasp candidates from a base-frame OBB.

Pure NumPy; no ROS, serial, robot or motion. This module generates and
geometry-filters candidates only. It deliberately does NOT claim strict SDK IK
reachability: the local host has no callable ArmPi Ultra SDK IK package, and
robot contact is not authorized here. Every candidate is marked
``ik_status = NOT_EVALUATED`` until a separate offline IK cache is supplied.
"""
from __future__ import annotations

import math
from typing import Iterable

import numpy as np

DEFAULT_PITCHES_DEG = (40.0, 45.0, 50.0, 55.0)


def _unit(v) -> np.ndarray:
    a = np.asarray(v, dtype=np.float64).reshape(3)
    n = float(np.linalg.norm(a))
    if not np.isfinite(n) or n < 1e-9:
        raise ValueError('axis must be a finite non-zero 3-vector')
    return a / n


def _wrap180(deg: float) -> float:
    value = (float(deg) + 180.0) % 360.0 - 180.0
    return 180.0 if value == -180.0 else value


def _yaw_from_axis(axis) -> float:
    a = _unit(axis)
    return math.degrees(math.atan2(a[1], a[0]))


def _rotation_matrix(pitch_deg: float, yaw_deg: float) -> np.ndarray:
    """Rz(yaw) @ Ry(pitch), matching the existing grid planner convention."""
    pitch = math.radians(float(pitch_deg))
    yaw = math.radians(float(yaw_deg))
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.asarray([
        [cy * cp, -sy, cy * sp],
        [sy * cp, cy, sy * sp],
        [-sp, 0.0, cp],
    ], dtype=np.float64)


def _obb_get(obb: dict, key: str):
    if key not in obb:
        raise ValueError(f'OBB missing {key}')
    return obb[key]


def generate_topdown_candidates(
    obb: dict,
    *,
    table_z_m: float,
    gripper_max_opening_m: float = 0.062,
    gripper_margin_m: float = 0.004,
    pregrasp_clearance_m: float = 0.060,
    pregrasp_clearances_m: Iterable[float] | None = None,
    pitches_deg: Iterable[float] = DEFAULT_PITCHES_DEG,
    min_table_clearance_m: float = 0.005,
    workspace: dict | None = None,
    require_clean_obb: bool = True,
    tool_tcp_endpoint_m: Iterable[float] | None = None,
    max_candidates: int = 64,
) -> dict:
    """Generate top-down OBB candidates and geometry gates.

    Required OBB keys are ``center_xyz``, ``top_center_xyz``,
    ``long_axis_xyz``, ``short_axis_xyz``, ``long_side_m``, ``short_side_m``
    and ``height_m``. Axes and points must be in the same frame as the caller.
    The OBB is not re-fitted or transformed here.

    ``pitch_deg`` is a requested SDK-IK pitch, not a verified joint solution.
    """
    center = np.asarray(_obb_get(obb, 'center_xyz'), dtype=np.float64).reshape(3)
    top = np.asarray(_obb_get(obb, 'top_center_xyz'), dtype=np.float64).reshape(3)
    long_axis = _unit(_obb_get(obb, 'long_axis_xyz'))
    short_axis = _unit(_obb_get(obb, 'short_axis_xyz'))
    long_side = float(_obb_get(obb, 'long_side_m'))
    short_side = float(_obb_get(obb, 'short_side_m'))
    height = float(_obb_get(obb, 'height_m'))
    if not all(np.isfinite(v) and v > 0 for v in (long_side, short_side, height)):
        raise ValueError('OBB sides/height must be finite positive metres')
    if not math.isfinite(table_z_m):
        raise ValueError('table_z_m must be finite')
    if not 0 < gripper_max_opening_m <= 1.0:
        raise ValueError('gripper_max_opening_m must be in (0,1]')
    if gripper_margin_m < 0 or pregrasp_clearance_m < 0:
        raise ValueError('margin and clearance must be non-negative')
    if pregrasp_clearances_m is None:
        clearances = [float(pregrasp_clearance_m)]
    else:
        clearances = []
        for value in pregrasp_clearances_m:
            value = float(value)
            if not math.isfinite(value) or value < 0:
                raise ValueError('pregrasp clearances must be finite non-negative')
            if value not in clearances:
                clearances.append(value)
        if not clearances:
            raise ValueError('pregrasp_clearances_m must not be empty')
        clearances.sort()
    if min_table_clearance_m < 0:
        raise ValueError('min_table_clearance_m must be non-negative')
    if max_candidates < 1:
        raise ValueError('max_candidates must be positive')
    tool = None
    if tool_tcp_endpoint_m is not None:
        tool = np.asarray(tool_tcp_endpoint_m, dtype=np.float64).reshape(3)
        if not np.isfinite(tool).all():
            raise ValueError('tool_tcp_endpoint_m must contain three finite metres')
    if workspace is not None:
        for key in ('r_min', 'r_max', 'z_min', 'z_max'):
            if key not in workspace or not math.isfinite(float(workspace[key])):
                raise ValueError(f'workspace missing finite {key}')
        if float(workspace['r_min']) < 0 or float(workspace['r_max']) < float(workspace['r_min']):
            raise ValueError('invalid workspace radius range')
    flags = list(obb.get('quality_flags') or [])
    if require_clean_obb and flags:
        quality_reject = [f'quality_flag:{flag}' for flag in flags]
    else:
        quality_reject = []

    # A parallel gripper is symmetric by 180 degrees. For a near-square OBB,
    # the long/short yaw choices are equivalent by roughly 90 degrees and are
    # collapsed; for a rectangle both closing directions stay separate.
    near_square = abs(long_side - short_side) <= max(0.002, 0.05 * max(long_side, short_side))
    yaw_long = _yaw_from_axis(long_axis)
    yaw_short = _yaw_from_axis(short_axis)
    options = [
        {'name': 'across_short', 'yaw_deg': yaw_long, 'width_m': short_side},
        {'name': 'across_long', 'yaw_deg': yaw_short, 'width_m': long_side},
    ]
    if near_square:
        # Same gripper pose modulo ~90 degrees; keep one, with width = short.
        options = [{'name': 'square_symmetric', 'yaw_deg': yaw_long,
                    'width_m': min(long_side, short_side)}]

    pitch_values = []
    for pitch in pitches_deg:
        pitch = float(pitch)
        if not math.isfinite(pitch):
            raise ValueError('pitches must be finite')
        if not 40.0 <= pitch <= 55.0:
            continue
        if pitch not in pitch_values:
            pitch_values.append(pitch)
    if not pitch_values:
        raise ValueError('no pitch in allowed 40..55 degree band')

    up = np.asarray([0.0, 0.0, 1.0])
    candidates = []
    for option in options:
        width = float(option['width_m'])
        opening_required = width + float(gripper_margin_m)
        opening_clearance = float(gripper_max_opening_m) - opening_required
        table_clearance = float(center[2] - table_z_m)
        for pitch in pitch_values:
            radial_yaw = math.degrees(math.atan2(center[1], center[0]))
            if tool is None:
                grasp_endpoint = center
                tool_applied = False
            else:
                rot = _rotation_matrix(pitch, radial_yaw)
                grasp_endpoint = center - rot @ tool
                tool_applied = True
            for clearance in clearances:
                pregrasp = top + up * clearance
                reasons = list(quality_reject)
                if opening_clearance < 0:
                    reasons.append('opening_exceeds_gripper')
                if table_clearance < float(min_table_clearance_m):
                    reasons.append('table_clearance_below_min')
                if workspace is not None:
                    r = float(math.hypot(center[0], center[1]))
                    if not float(workspace['r_min']) <= r <= float(workspace['r_max']):
                        reasons.append('grasp_radial_outside_workspace')
                    if not float(workspace['z_min']) <= center[2] <= float(workspace['z_max']):
                        reasons.append('grasp_z_outside_workspace')
                    if not float(workspace['z_min']) <= pregrasp[2] <= float(workspace['z_max']):
                        reasons.append('pregrasp_z_outside_workspace')
                if tool is None:
                    pregrasp_endpoint = pregrasp
                else:
                    pregrasp_endpoint = pregrasp - rot @ tool
                # Score is only an ordering heuristic. Higher is better.
                score = (1000.0 * max(opening_clearance, 0.0)
                         + 100.0 * max(table_clearance, 0.0)
                         - 0.1 * abs(_wrap180(option['yaw_deg']))
                         + 0.01 * pitch
                         - 0.01 * clearance)
                candidates.append({
                    'id': len(candidates),
                    'grasp_axis': option['name'],
                    'yaw_deg': _wrap180(option['yaw_deg']),
                    'pitch_deg': pitch,
                    'pregrasp_clearance_m': clearance,
                    'width_m': width,
                    'opening_required_m': opening_required,
                    'opening_clearance_m': opening_clearance,
                    'grasp_center_xyz': [float(v) for v in center],
                    'pregrasp_center_xyz': [float(v) for v in pregrasp],
                    'grasp_endpoint_xyz': [float(v) for v in grasp_endpoint],
                    'pregrasp_endpoint_xyz': [float(v) for v in pregrasp_endpoint],
                    'tool_offset_applied': tool_applied,
                    'tool_yaw_radial_deg': radial_yaw,
                    'top_center_xyz': [float(v) for v in top],
                    'table_clearance_m': table_clearance,
                    'approach_axis_xyz': [0.0, 0.0, -1.0],
                    'score': float(score),
                    'accepted': not reasons,
                    'rejection_reasons': reasons,
                    'ik_status': 'NOT_EVALUATED',
                    'ik_reason': 'geometry-only; exact SDK IK probe required',
                })
    candidates.sort(key=lambda row: (row['accepted'], row['score']), reverse=True)
    candidates = candidates[:int(max_candidates)]
    accepted = [row for row in candidates if row['accepted']]
    rejected = [row for row in candidates if not row['accepted']]
    return {
        'schema': 'topdown-grasp-candidates-v1',
        'status': 'OK' if accepted else 'NO_CANDIDATES',
        'frame': obb.get('frame', 'base'),
        'obb': {
            'center_xyz': [float(v) for v in center],
            'top_center_xyz': [float(v) for v in top],
            'long_side_m': long_side,
            'short_side_m': short_side,
            'height_m': height,
            'quality_flags': flags,
        },
        'config': {
            'table_z_m': float(table_z_m),
            'gripper_max_opening_m': float(gripper_max_opening_m),
            'gripper_margin_m': float(gripper_margin_m),
            'pregrasp_clearance_m': float(pregrasp_clearance_m),
            'pregrasp_clearances_m': [float(v) for v in clearances],
            'pitches_deg': pitch_values,
            'min_table_clearance_m': float(min_table_clearance_m),
            'workspace': workspace,
            'require_clean_obb': bool(require_clean_obb),
            'tool_tcp_endpoint_m': None if tool is None else [float(v) for v in tool],
            'tool_rotation_convention': 'Rz(radial_yaw) @ Ry(pitch)',
        },
        'candidate_count': len(candidates),
        'accepted_count': len(accepted),
        'rejected_count': len(rejected),
        'candidates': candidates,
        'accepted': accepted,
        'rejected': rejected,
        'reachability': {
            'status': 'NOT_EVALUATED',
            'sdk_ik_available': False,
            'collision_model_available': False,
            'reason': 'SDK IK exists in the robot container but is not called by this geometry generator',
            'required_next': 'run 13_ik_check_candidates.py (pure get_ik) then add tool offset and collision',
        },
        'note': ('Geometry candidates only; not a robot pose or motion authorization. '
                 'When tool_tcp_endpoint_m is supplied, endpoint targets are computed '
                 'with radial yaw; this is not a validated physical TCP model.'),
    }
