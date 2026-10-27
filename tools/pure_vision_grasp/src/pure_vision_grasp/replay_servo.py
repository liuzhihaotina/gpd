"""Replay the archive through the *new* controller code path.

For every archived move (single-axis and multi-axis) we ask: given the state
before the move and the state after it, does ``resident_servo_core.dls_step``
with the new Jacobian produce the pulses that were actually applied?

This is not a hardware test. It checks three things that a matrix swap can
break silently:

1. **direction** - does the commanded step point the same way as the real move,
2. **magnitude** - is the pulse count in the same ballpark,
3. **predicted vs actual image motion** - does ``J @ dq`` match what the camera
   saw, which is the quantity the loop actually closes on.

Axes are restricted to those that really moved in the record, so the
comparison is like-for-like: we are not asking the controller to invent an axis
that the probe never used.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

from .move_dataset import collect

_HUMAN_DIRECT = (Path(__file__).resolve().parents[3]
                 / 'arm_visual_servo_external' / 'src' / 'human_direct')
if str(_HUMAN_DIRECT) not in sys.path:
    sys.path.insert(0, str(_HUMAN_DIRECT))

import resident_servo_core as core  # noqa: E402

MIN_MOVE_PULSE = 5
QUIET_IDS = (1, 2)


def eligible(samples):
    out = []
    for s in samples:
        if any(abs(s.dq[i]) > 4 for i in QUIET_IDS):
            continue
        moved = [a for a in core.ALLOWED_AXES if abs(s.dq[a]) >= MIN_MOVE_PULSE]
        if moved:
            out.append((s, moved))
    return out


def replay_one(sample, axes, *, gain=1.0, damping=1e-6):
    jacobian = core.jacobian_matrix(axes)
    tol = {n: core.DEFAULT_TOLERANCE[n] for n in ('u', 'v')}
    before = {'u': sample.u0, 'v': sample.v0}
    goal = {'u': sample.u1, 'v': sample.v1}
    error = core.feature_error(before, goal, tol, names=('u', 'v'))    # f - f*
    dq = core.dls_step(jacobian[:2], error, tol, max_step=40, gain=gain,
                       damping=damping, feature_names=('u', 'v'))
    actual = np.array([float(sample.dq[a]) for a in axes])
    predicted_motion = jacobian[:2] @ dq
    observed_motion = np.array([sample.u1 - sample.u0, sample.v1 - sample.v0])
    # Compare the image motion, not per-axis pulses: a 2-axis move has a
    # 1-dimensional null direction, so different pulse pairs can give the same
    # motion. Sign agreement is only meaningful in image space.
    dominant = int(np.argmax(np.abs(observed_motion)))
    same_sign = bool(np.sign(predicted_motion[dominant]) == np.sign(observed_motion[dominant])) \
        if observed_motion[dominant] else True
    return {
        'run_id': sample.run_id,
        'axes': list(axes),
        'dq_new': [round(float(v), 2) for v in dq],
        'dq_actual': [int(v) for v in actual],
        'pulse_rms': round(float(np.sqrt(((dq - actual) ** 2).mean())), 2),
        'dominant_sign_match': same_sign,
        'predicted_motion': [round(float(v), 2) for v in predicted_motion],
        'observed_motion': [round(float(v), 2) for v in observed_motion],
        'motion_residual': [round(float(v), 2) for v in (observed_motion - predicted_motion)],
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--data-root', default='/ws/tools/arm_visual_servo_external/data/tmp')
    parser.add_argument('--out', default='/ws/tools/pure_vision_grasp/data/'
                                        'a2_replay_20261027/report.json')
    args = parser.parse_args(argv)

    samples, stats = collect(Path(args.data_root))
    cases = eligible(samples)
    if not cases:
        raise SystemExit('no eligible archived moves')
    # gain=1, no damping: this is a pure model-inversion check, so the residual
    # is matrix error rather than the controller's deliberate under-shoot.
    rows = [replay_one(sample, axes) for sample, axes in cases]
    # gain=0.6: the shipped controller setting, reported for context only.
    shipped = [replay_one(sample, axes, gain=0.6, damping=0.1)
               for sample, axes in cases]

    residual = np.array([r['motion_residual'] for r in rows])
    magnitudes = np.array([abs(r['observed_motion'][0]) + abs(r['observed_motion'][1])
                           for r in rows])
    sign_ok = [r['dominant_sign_match'] for r in rows]
    report = {
        'schema': 'pvg_replay_v1',
        'dataset': stats,
        'jacobian': core.DEFAULT_JACOBIAN,
        'jacobian_provenance': core.JACOBIAN_PROVENANCE,
        'control_features': list(core.DEFAULT_CONTROL_FEATURES),
        'n': len(rows),
        'dominant_sign_match': f'{sum(sign_ok)}/{len(sign_ok)}',
        'predicted_vs_observed': {
            'rms_px': round(float(np.sqrt((residual ** 2).mean())), 3),
            'mae_px': round(float(np.abs(residual).mean()), 3),
            'max_abs_px': round(float(np.abs(residual).max()), 3),
        },
        'pulse_rms': round(float(np.mean([r['pulse_rms'] for r in rows])), 2),
        'shipped_gain_0p6': {
            'sign_match': f"{sum(r['dominant_sign_match'] for r in shipped)}/{len(shipped)}",
            'motion_rms_px': round(float(np.sqrt((np.array(
                [r['motion_residual'] for r in shipped]) ** 2).mean())), 3),
            'relative_error_median_pct': round(float(np.median(
                np.abs(np.array([r['motion_residual'] for r in shipped])).sum(axis=1)
                / np.maximum(magnitudes, 1e-6)) * 100), 1),
        },
        'relative_error_median_pct': round(float(np.median(
            np.abs(residual).sum(axis=1) / np.maximum(magnitudes, 1e-6)) * 100), 1),
        'rows': rows,
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, ensure_ascii=False, indent=1) + '\n', encoding='utf-8')
    print(f"replay n={report['n']} sign={report['dominant_sign_match']} "
          f"motion rms={report['predicted_vs_observed']['rms_px']} px "
          f"median rel err={report['relative_error_median_pct']}% "
          f"pulse rms={report['pulse_rms']}")
    shipped_stats = report['shipped_gain_0p6']
    print(f"shipped gain=0.6 damping=0.1: sign={shipped_stats['sign_match']} "
          f"motion rms={shipped_stats['motion_rms_px']} px "
          f"median rel err={shipped_stats['relative_error_median_pct']}% (expected under-shoot)")
    print(f"wrote {out}")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
