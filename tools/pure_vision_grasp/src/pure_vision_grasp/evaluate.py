"""Held-out validation of the fitted image Jacobian on multi-axis moves.

The single-axis probes used for fitting are all individual joints. The moves
that actually failed on hardware were multi-axis (DLS sends ID3/4/5/6 at once),
so this is the honest test: can the matrix predict a *combined* move?

Input: archived ``visual_move_*`` records. A move is eligible when only the
four controllable joints moved (ID1/ID2 quiet) and at least one of them moved
by the minimum effective pulse.

Reported: per-move residual, RMS, and the same numbers for the currently
deployed ``DEFAULT_JACOBIAN``. No robot IO.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from .jacobian import CONTROL_AXES, ImageJacobian, evaluate_on_moves
from .move_dataset import collect

QUIET_IDS = (1, 2)
QUIET_TOLERANCE = 4
MIN_MOVE_PULSE = 5


def eligible_moves(samples):
    out = []
    for s in samples:
        if s.single_axis() is not None:
            continue
        if any(abs(s.dq[i]) > QUIET_TOLERANCE for i in QUIET_IDS):
            continue
        if max(abs(s.dq[a]) for a in CONTROL_AXES) < MIN_MOVE_PULSE:
            continue
        out.append(s)
    return out


def render(report: dict) -> str:
    lines = [
        '# A0b 多轴留出验证',
        '',
        '在从未参与拟合的多轴动作上，比较「本数据重拟矩阵」与「现役 DEFAULT_JACOBIAN」。',
        '',
        f"- 单轴拟合样本 {report['fit_samples']} 条，s_ref = {report['s_ref']}",
        f"- 多轴留出样本 {report['validation']['n']} 条",
        '',
        '| 矩阵 | 深度缩放 | RMS (px) | MAE (px) | 最大误差 (px) |',
        '|---|---|---:|---:|---:|',
    ]
    for key, label in (('fitted', '本数据重拟'), ('reference', '现役')):
        for scaled in (False, True):
            entry = report[key]['depth_scaled' if scaled else 'flat']
            if not entry.get('n'):
                continue
            lines.append(f"| {label} | {'是' if scaled else '否'} "
                         f"| {entry['rms_px']:.2f} | {entry['mae_px']:.2f} "
                         f"| {entry['max_abs_px']:.2f} |")
    lines += ['', '## 逐条残差', '',
              '| run | pulses (3,4,5,6) | 实测 (du,dv) | 重拟预测 | 现役预测 |',
              '|---|---|---|---|---|']
    for row in report['fitted']['flat']['rows']:
        ref = next((r for r in report['reference']['flat']['rows']
                    if r['run_id'] == row['run_id']), None)
        pulses = ','.join(str(row['pulses'][str(a)]) for a in CONTROL_AXES)
        obs = ','.join(f'{v:+.1f}' for v in row['observed'])
        pred = ','.join(f'{v:+.1f}' for v in row['predicted'])
        refp = ','.join(f'{v:+.1f}' for v in ref['predicted']) if ref else '-'
        lines.append(f"| {row['run_id']} | {pulses} | {obs} | {pred} | {refp} |")
    return '\n'.join(lines) + '\n'


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--data-root', default='/ws/tools/arm_visual_servo_external/data/tmp')
    parser.add_argument('--out-dir',
                        default='/ws/tools/pure_vision_grasp/data/a0b_multiaxis_validation_20261027')
    args = parser.parse_args(argv)

    samples, stats = collect(Path(args.data_root))
    singles = [s for s in samples if s.single_axis() is not None]
    moves = eligible_moves(samples)
    if not singles:
        raise SystemExit('no single-axis samples to fit from')
    if not moves:
        raise SystemExit('no eligible multi-axis moves to validate on')

    fitted = ImageJacobian.from_samples(singles)
    reference = ImageJacobian.reference()
    report = {
        'dataset': stats,
        'fit_samples': len(singles),
        's_ref': round(fitted.s_ref, 3),
        'validation_moves': len(moves),
        'fitted': {
            'flat': evaluate_on_moves(fitted, moves),
            'depth_scaled': evaluate_on_moves(fitted, moves, depth_scaled=True),
        },
        'reference': {
            'flat': evaluate_on_moves(reference, moves),
            'depth_scaled': evaluate_on_moves(reference, moves, depth_scaled=True),
        },
        'fitted_matrix': fitted.as_dict(),
    }
    report['validation'] = report['fitted']['flat']
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / 'report.json').write_text(
        json.dumps(report, ensure_ascii=False, indent=1) + '\n', encoding='utf-8')
    (out_dir / 'report.md').write_text(render(report), encoding='utf-8')

    for key, label in (('fitted', 'refit'), ('reference', 'deployed')):
        flat = report[key]['flat']
        scaled = report[key]['depth_scaled']
        print(f"{label:9s} n={flat['n']} rms={flat['rms_px']:.2f} "
              f"max={flat['max_abs_px']:.2f} | depth-scaled rms={scaled['rms_px']:.2f}")
    print(f"fitted matrix: {json.dumps(report['fitted_matrix']['rows'])}")
    print(f"wrote {out_dir/'report.md'}")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
