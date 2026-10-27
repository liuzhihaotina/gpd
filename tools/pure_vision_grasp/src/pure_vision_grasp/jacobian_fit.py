"""A0: fit the image Jacobian from archived single-axis arm moves.

Question this answers: is the current, single-pose constant Jacobian
(``resident_servo_core.DEFAULT_JACOBIAN``) leaving accuracy on the table, and
does conditioning it on arm pose help on *unseen* poses?

Two models are fitted per (joint, image feature):

  C  constant      d(feature) = J[j, f] * dq_j
  P  pose-dependent d(feature) = dq_j * (w0 + sum_k wk * a_k)      a = normalised pose

Both are linear in their parameters and have no intercept, because zero pulse
must produce zero image motion. Noise is modelled as additive pixels, so the
pulse factor belongs in the design matrix, not in the target.

Evaluation is leave-one-pose-cluster-out (k-means over normalised pose), which
is the honest test: near-duplicate poses (+30 / -30 at the same arm state) stay
in the same fold, so a fold's held-out errors cannot be memorised.

Reported numbers are pixel residuals, not a claim of geometric accuracy.
No robot IO, no ROS.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

from .move_dataset import CONTROL_AXES, Sample, collect

FEATURES = ('u', 'v', 's')
POSE_IDS = (3, 4, 5, 6)
HOME_PULSE = {1: 300, 2: 500, 3: 110, 4: 825, 5: 600, 6: 500}

# Provenance: arm_visual_servo_external/src/human_direct/resident_servo_core.py
# "least squares over the 11 hardware deltas of dual_grasp_20261025_225553_auto1
#  (near-grasp pose, s ~103..141)"; ID4 column rests on 2 samples.
REFERENCE_JACOBIAN = {
    6: (2.98, -0.08, 0.04),
    5: (-0.24, 2.03, -0.52),
    3: (-0.05, 2.83, -0.26),
    4: (-0.21, -3.60, 0.77),
}

MIN_SAMPLES_POSE_MODEL = 12
MIN_SAMPLES_POSE_CV = 15
MIN_SAMPLES_ANY = 4
RIDGE = 1e-6
# Pose terms used by each model. Full = ID3..ID6; compact drops ID6 (base yaw
# mostly rotates the image about its centre, so its column adds variance
# without explaining centroid motion at the sample counts we have).
TERMS_FULL = (3, 4, 5, 6)
TERMS_COMPACT = (3, 4, 5)


def pose_vector(sample: Sample) -> np.ndarray:
    return np.array([float(sample.pose[i]) for i in POSE_IDS])


def normaliser(samples: list[Sample]) -> tuple[np.ndarray, np.ndarray]:
    raw = np.array([pose_vector(s) for s in samples])
    mu = raw.mean(axis=0)
    sigma = raw.std(axis=0)
    sigma[sigma < 1e-9] = 1.0
    return mu, sigma


def basis(pose: np.ndarray, mu: np.ndarray, sigma: np.ndarray,
          terms: tuple[int, ...] = TERMS_FULL) -> np.ndarray:
    a = (pose - mu) / sigma
    index = [POSE_IDS.index(i) for i in terms]
    return np.concatenate([[1.0], a[index]])


def fit_constant(samples: list[Sample], axis: int, feature: str) -> float:
    dq = np.array([s.dq[axis] for s in samples], dtype=float)
    df = np.array([s.delta(feature) for s in samples], dtype=float)
    denom = float(dq @ dq)
    return 0.0 if denom == 0.0 else float(dq @ df) / denom


def fit_scale_model(samples: list[Sample], axis: int, feature: str,
                    s_mean: float) -> float:
    """df = J * (s0 / s_mean) * dq.  Apparent size ~ 1/depth, and pixel motion
    per pulse scales with 1/depth, so this is the physically motivated 1-param
    model between 'constant' and 'pose linear'."""
    x = np.array([s.dq[axis] * (s.s0 / s_mean) for s in samples], dtype=float)
    y = np.array([s.delta(feature) for s in samples], dtype=float)
    denom = float(x @ x)
    return 0.0 if denom == 0.0 else float(x @ y) / denom


def predict_scale_model(j: float, sample: Sample, axis: int, s_mean: float) -> float:
    return j * (sample.s0 / s_mean) * sample.dq[axis]


def fit_pose_model(samples: list[Sample], axis: int, feature: str,
                   mu: np.ndarray, sigma: np.ndarray,
                   terms: tuple[int, ...] = TERMS_FULL) -> np.ndarray:
    rows, target = [], []
    for s in samples:
        dq = float(s.dq[axis])
        rows.append(dq * basis(pose_vector(s), mu, sigma, terms))
        target.append(s.delta(feature))
    x = np.array(rows)
    y = np.array(target)
    gram = x.T @ x + RIDGE * np.eye(x.shape[1])
    return np.linalg.solve(gram, x.T @ y)


def predict_pose_model(weights: np.ndarray, sample: Sample, axis: int, feature: str,
                       mu: np.ndarray, sigma: np.ndarray,
                       terms: tuple[int, ...] = TERMS_FULL) -> float:
    dq = float(sample.dq[axis])
    return float(dq * (basis(pose_vector(sample), mu, sigma, terms) @ weights))


def kmeans_labels(points: np.ndarray, k: int, iters: int = 60) -> np.ndarray:
    """Deterministic k-means (quantile-spread seeds), then merge undersized
    clusters into their nearest neighbour so no fold has a single member."""
    n = len(points)
    k = max(1, min(k, n))
    order = np.argsort(points[:, 0] + 0.5 * points[:, -1])
    seeds = [order[min(n - 1, int((i + 0.5) * n / k))] for i in range(k)]
    centres = points[seeds].copy()
    labels = np.zeros(n, dtype=int)
    for _ in range(iters):
        dist = ((points[:, None, :] - centres[None, :, :]) ** 2).sum(axis=2)
        new = dist.argmin(axis=1)
        if np.array_equal(new, labels):
            break
        labels = new
        for c in range(k):
            members = points[labels == c]
            if len(members):
                centres[c] = members.mean(axis=0)
    # merge clusters smaller than min_fold into nearest remaining centroid
    min_fold = max(2, min(3, n // 3))
    while len(set(labels.tolist())) > 1:
        counts = {c: int((labels == c).sum()) for c in set(labels.tolist())}
        small = [c for c, m in counts.items() if m < min_fold]
        if not small:
            break
        victim = min(small, key=lambda c: (counts[c], c))
        others = [c for c in counts if c != victim]
        centre = points[labels == victim].mean(axis=0)
        host = min(others, key=lambda c: float(((points[labels == c].mean(axis=0) - centre) ** 2).sum()))
        labels[labels == victim] = host
    # relabel compactly
    remap = {c: i for i, c in enumerate(sorted(set(labels.tolist())))}
    return np.array([remap[c] for c in labels])


def residuals_constant(samples, axis, feature, j):
    return np.array([s.delta(feature) - j * s.dq[axis] for s in samples])


def summary_stats(resid: np.ndarray) -> dict:
    if resid.size == 0:
        return {'n': 0}
    return {
        'n': int(resid.size),
        'rms_px': round(float(np.sqrt((resid ** 2).mean())), 4),
        'mae_px': round(float(np.abs(resid).mean()), 4),
        'max_abs_px': round(float(np.abs(resid).max()), 4),
    }


def cross_validate(samples: list[Sample], folds: int) -> dict:
    """Leave-one-pose-cluster-out comparison of model C, P-compact and P-full."""
    if len(samples) < 2 * folds:
        return {'status': 'TOO_FEW_SAMPLES', 'n': len(samples)}
    mu, sigma = normaliser(samples)
    points = np.array([((pose_vector(s) - mu) / sigma) for s in samples])
    labels = kmeans_labels(points, folds)
    fold_sizes = {int(k): int((labels == k).sum()) for k in sorted(set(labels.tolist()))}
    out = {'folds': int(len(fold_sizes)), 'fold_sizes_allsingles': fold_sizes, 'per_axis': {}}
    for axis in CONTROL_AXES:
        axis_samples = [s for s in samples if s.single_axis() == axis]
        if len(axis_samples) < MIN_SAMPLES_ANY:
            out['per_axis'][str(axis)] = {'status': 'INSUFFICIENT_SAMPLES', 'n': len(axis_samples)}
            continue
        idx = {id(s): i for i, s in enumerate(samples)}
        axis_labels = np.array([labels[idx[id(s)]] for s in axis_samples])
        s_mean = float(np.mean([s.s0 for s in samples])) if samples else 1.0
        unique = set(axis_labels.tolist())
        fold_counts = {c: int((axis_labels == c).sum()) for c in unique}
        cv_mode = 'pose_cluster'
        if (len(axis_samples) < MIN_SAMPLES_POSE_CV or len(unique) < 3
                or min(fold_counts.values()) < 2):
            # Fewer than 15 samples per axis, or a fold with a single member:
            # pose-conditioned prediction is not identifiable and cluster CV
            # would extrapolate. Fall back to leave-one-out, which still gives
            # an honest held-out number for the 1-parameter models.
            axis_labels = np.arange(len(axis_samples))
            cv_mode = 'leave_one_out'
        entry = {'n': len(axis_samples), 'cv_mode': cv_mode,
                 'fold_sizes': {int(k): int((axis_labels == k).sum())
                                for k in sorted(set(axis_labels.tolist()))}}
        for feature in FEATURES:
            err_c, err_s, err_pc, err_pf = [], [], [], []
            for fold in sorted(set(axis_labels.tolist())):
                train = [s for s, l in zip(axis_samples, axis_labels) if l != fold]
                test = [s for s, l in zip(axis_samples, axis_labels) if l == fold]
                if len(train) < 2 or not test:
                    continue
                j_const = fit_constant(train, axis, feature)
                j_scale = fit_scale_model(train, axis, feature, s_mean)
                w_compact = fit_pose_model(train, axis, feature, mu, sigma, TERMS_COMPACT)
                w_full = fit_pose_model(train, axis, feature, mu, sigma, TERMS_FULL)
                for s in test:
                    err_c.append(s.delta(feature) - j_const * s.dq[axis])
                    err_s.append(s.delta(feature) - predict_scale_model(j_scale, s, axis, s_mean))
                    err_pc.append(s.delta(feature) - predict_pose_model(
                        w_compact, s, axis, feature, mu, sigma, TERMS_COMPACT))
                    err_pf.append(s.delta(feature) - predict_pose_model(
                        w_full, s, axis, feature, mu, sigma, TERMS_FULL))
            entry[feature] = {
                'constant': summary_stats(np.array(err_c)),
                'scale_model': summary_stats(np.array(err_s)),
                'pose_compact': summary_stats(np.array(err_pc)),
                'pose_full': summary_stats(np.array(err_pf)),
            }
        out['per_axis'][str(axis)] = entry
    return out


def fit_all(samples: list[Sample]) -> dict:
    singles = [s for s in samples if s.single_axis() is not None]
    mu, sigma = normaliser(singles) if singles else (np.zeros(4), np.ones(4))
    s_mean = float(np.mean([s.s0 for s in singles])) if singles else 1.0
    home_basis = basis(np.array([float(HOME_PULSE[i]) for i in POSE_IDS]), mu, sigma)
    report = {
        'n_singles': len(singles),
        'pose_normalisation': {
            'ids': list(POSE_IDS),
            'mean': [round(float(v), 2) for v in mu],
            'std': [round(float(v), 2) for v in sigma],
        },
        'size_range': {
            's_mean': round(s_mean, 3) if singles else None,
            's_min': round(min((s.s0 for s in singles), default=0.0), 3),
            's_max': round(max((s.s0 for s in singles), default=0.0), 3),
        },
        'per_axis': {},
    }
    for axis in CONTROL_AXES:
        axis_samples = [s for s in singles if s.single_axis() == axis]
        entry = {
            'n': len(axis_samples),
            'pulse_range': (
                [min(s.dq[axis] for s in axis_samples), max(s.dq[axis] for s in axis_samples)]
                if axis_samples else None
            ),
            'features': {},
            'flags': [],
        }
        if len(axis_samples) < MIN_SAMPLES_ANY:
            entry['flags'].append('INSUFFICIENT_SAMPLES')
        elif len(axis_samples) < MIN_SAMPLES_POSE_MODEL:
            entry['flags'].append('POSE_MODEL_UNDERDETERMINED')
        for feature in FEATURES:
            feature_entry = {}
            if axis_samples:
                j_const = fit_constant(axis_samples, axis, feature)
                resid = residuals_constant(axis_samples, axis, feature, j_const)
                j_scale = fit_scale_model(axis_samples, axis, feature, s_mean)
                scale_resid = np.array([
                    s.delta(feature) - predict_scale_model(j_scale, s, axis, s_mean)
                    for s in axis_samples])
                ref_j = REFERENCE_JACOBIAN[axis][FEATURES.index(feature)]
                ref_resid = residuals_constant(axis_samples, axis, feature, ref_j)
                weights = fit_pose_model(axis_samples, axis, feature, mu, sigma, TERMS_FULL)
                pred = np.array([predict_pose_model(weights, s, axis, feature, mu, sigma)
                                 for s in axis_samples])
                obs = np.array([s.delta(feature) for s in axis_samples])
                feature_entry = {
                    'constant_J': round(j_const, 4),
                    'constant_fit': summary_stats(resid),
                    'scale_J': round(j_scale, 4),
                    'scale_fit': summary_stats(scale_resid),
                    'reference_J': ref_j,
                    'reference_fit': summary_stats(ref_resid),
                    'pose_model_fit': summary_stats(obs - pred),
                    'pose_model_at_home': round(float(home_basis @ weights), 4),
                    'pose_model_weights': [round(float(w), 4) for w in weights],
                    'samples': [
                        {'run_id': s.run_id, 'pulse': s.dq[axis], 's0': round(s.s0, 3),
                         'observed': round(s.delta(feature), 3),
                         'constant_pred': round(j_const * s.dq[axis], 3),
                         'scale_pred': round(predict_scale_model(j_scale, s, axis, s_mean), 3),
                         'reference_pred': round(ref_j * s.dq[axis], 3)}
                        for s in axis_samples],
                }
            entry['features'][feature] = feature_entry
        # A deployed constant that cannot explain this dataset is worth naming
        # explicitly: it means the shipped matrix does not transfer to these poses.
        for feature in FEATURES:
            f = entry['features'].get(feature) or {}
            if not f or not f['constant_fit'].get('n'):
                continue
            const_rms = f['constant_fit']['rms_px']
            ref_rms = f['reference_fit']['rms_px']
            if const_rms > 0 and ref_rms > 2.0 * const_rms and ref_rms > 3.0:
                flag = f'REFERENCE_J_MISMATCH_{feature.upper()}'
                if flag not in entry['flags']:
                    entry['flags'].append(flag)
        report['per_axis'][str(axis)] = entry
    return report


def render_markdown(report: dict, stats: dict, cv: dict, source: str) -> str:
    lines = [
        '# A0 图像雅可比拟合报告',
        '',
        '自动生成，勿手改。解读见同目录 `findings.md`。',
        '',
        f'数据源：`{source}`',
        '',
        '## 数据',
        '',
        f"- 目录 {stats['directories']} 个，可用 commanded {stats['commanded_usable']} 条",
        f"- 单轴样本 {stats['single_axis']} 条，其余 {stats['multi_axis_or_unusable']} 条为多轴或不可用",
        f"- 各轴样本数：{stats['single_axis_per_joint']}",
        f"- 丢弃原因：{stats['rejected']}",
        '',
        '## 单轴残差（in-sample，px）',
        '',
        '`参考 J` 为 `resident_servo_core.DEFAULT_JACOBIAN`（11 样本、单一位形）。',
        '`尺度 J` 为 `df = J*(s0/s̄)*dq`，s0 为动作前红块 `sqrt(pixel count)`。',
        '',
        '| 轴 | n | 特征 | 常量 J | 尺度 J | 参考 J | 常量 RMS | 尺度 RMS | 参考 RMS | flags |',
        '|---|---:|---|---:|---:|---:|---:|---:|---:|---|',
    ]
    for axis in CONTROL_AXES:
        entry = report['per_axis'][str(axis)]
        flags = ','.join(entry['flags']) or '-'
        for feature in ('u', 'v'):
            f = entry['features'].get(feature) or {}
            if not f:
                lines.append(f"| ID{axis} | {entry['n']} | {feature} | - | - | - | - | - | - | {flags} |")
                continue
            lines.append(
                f"| ID{axis} | {entry['n']} | {feature} | {f['constant_J']:+.3f} "
                f"| {f['scale_J']:+.3f} | {f['reference_J']:+.3f} "
                f"| {f['constant_fit']['rms_px']:.2f} | {f['scale_fit']['rms_px']:.2f} "
                f"| {f['reference_fit']['rms_px']:.2f} | {flags} |"
            )
    lines += ['', '## 留出验证（未见位形/样本，px）', '']
    if cv.get('status') == 'TOO_FEW_SAMPLES':
        lines.append(f"样本不足：{cv}")
    else:
        lines += [
            f"折数 {cv['folds']}，全单轴折大小 {cv['fold_sizes_allsingles']}", '',
            '| 轴 | 模式 | 折大小 | 特征 | 常量 | 尺度 | 位形-紧凑(3,4,5) | 位形-全(3,4,5,6) |',
            '|---|---|---|---|---:|---:|---:|---:|',
        ]
        for axis in CONTROL_AXES:
            entry = cv['per_axis'].get(str(axis), {})
            if entry.get('status'):
                lines.append(f"| ID{axis} | - | - | - | - | - | - | {entry['status']} |")
                continue
            for feature in FEATURES:
                c = entry[feature]['constant']
                sc = entry[feature]['scale_model']
                pc = entry[feature]['pose_compact']
                pf = entry[feature]['pose_full']
                if not c.get('n'):
                    continue
                if entry['cv_mode'] == 'leave_one_out':
                    pose_txt = 'n/a | n/a'
                else:
                    pose_txt = f"{pc['rms_px']:.2f} | {pf['rms_px']:.2f}"
                lines.append(
                    f"| ID{axis} | {entry['cv_mode']} | {entry['fold_sizes']} | {feature} "
                    f"| {c['rms_px']:.2f} | {sc['rms_px']:.2f} | {pose_txt} |"
                )
    return '\n'.join(lines) + '\n'


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--data-root', default='/ws/tools/arm_visual_servo_external/data/tmp')
    parser.add_argument('--out-dir', default='/ws/tools/pure_vision_grasp/data/a0_jacobian_fit_20261027')
    parser.add_argument('--folds', type=int, default=4)
    args = parser.parse_args(argv)

    samples, stats = collect(Path(args.data_root))
    singles = [s for s in samples if s.single_axis() is not None]
    report = fit_all(samples)
    cv = cross_validate(singles, args.folds)

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    payload = {'dataset': stats, 'fit': report, 'cross_validation': cv}
    (out_dir / 'report.json').write_text(
        json.dumps(payload, ensure_ascii=False, indent=1) + '\n', encoding='utf-8')
    (out_dir / 'report.md').write_text(
        render_markdown(report, stats, cv, args.data_root), encoding='utf-8')

    for axis in CONTROL_AXES:
        entry = report['per_axis'][str(axis)]
        for feature in ('u', 'v'):
            f = entry['features'].get(feature) or {}
            if not f:
                continue
            cv_axis = cv.get('per_axis', {}).get(str(axis), {})
            if cv_axis.get('status'):
                cv_txt = cv_axis['status']
            else:
                c = cv_axis[feature]['constant']['rms_px']
                sc = cv_axis[feature]['scale_model']['rms_px']
                pc = cv_axis[feature]['pose_compact']['rms_px']
                pf = cv_axis[feature]['pose_full']['rms_px']
                cv_txt = f'cv const/scale/compact/full {c:.2f}/{sc:.2f}/{pc:.2f}/{pf:.2f}'
            print(f"ID{axis} n={entry['n']:3d} {feature}: constJ={f['constant_J']:+.3f} "
                  f"scaleJ={f['scale_J']:+.3f} refJ={f['reference_J']:+.3f} "
                  f"rms const {f['constant_fit']['rms_px']:.2f} scale {f['scale_fit']['rms_px']:.2f} "
                  f"ref {f['reference_fit']['rms_px']:.2f} | {cv_txt}"
                  f"{'  ' + ','.join(entry['flags']) if entry['flags'] else ''}")
    print(f"wrote {out_dir/'report.json'}")
    print(f"wrote {out_dir/'report.md'}")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
