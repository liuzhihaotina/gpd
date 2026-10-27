"""Analysis-side view of the image Jacobian.

The implementation lives next to the robot code
(``arm_visual_servo_external/src/human_direct/servo_jacobian.py``) because that
is what gets deployed into the container. This module re-exports it so the
offline track has one source of truth, and adds the analysis-only helpers.

Importing this module inserts the sibling ``human_direct`` directory onto
``sys.path``; that is deliberate and documented in the README.
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

_HUMAN_DIRECT = (Path(__file__).resolve().parents[3]
                 / 'arm_visual_servo_external' / 'src' / 'human_direct')
if not _HUMAN_DIRECT.is_dir():
    raise ImportError(f'robot-side module directory missing: {_HUMAN_DIRECT}')
if str(_HUMAN_DIRECT) not in sys.path:
    sys.path.insert(0, str(_HUMAN_DIRECT))

from servo_jacobian import (  # noqa: E402
    CONTROL_AXES,
    FEATURES,
    MAX_GAIN_FACTOR,
    MAX_REL_UPDATE,
    MIN_EFFECTIVE_PULSE,
    MIN_OBSERVED_MOTION_PX,
    MIN_PULSE_FOR_UPDATE,
    REFERENCE_JACOBIAN,
    ImageJacobian,
    quantise_pulses,
)

__all__ = [
    'CONTROL_AXES', 'FEATURES', 'ImageJacobian', 'quantise_pulses',
    'REFERENCE_JACOBIAN', 'MAX_GAIN_FACTOR', 'MAX_REL_UPDATE',
    'MIN_EFFECTIVE_PULSE', 'MIN_OBSERVED_MOTION_PX', 'MIN_PULSE_FOR_UPDATE',
    'evaluate_on_moves',
]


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
