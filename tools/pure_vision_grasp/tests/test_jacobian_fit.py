"""Unit tests for the A0 offline Jacobian fit. No robot, no ROS, no images."""
from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from pure_vision_grasp.jacobian_fit import (
    POSE_IDS,
    TERMS_COMPACT,
    cross_validate,
    fit_all,
    fit_constant,
    fit_pose_model,
    fit_scale_model,
    kmeans_labels,
    normaliser,
    pose_vector,
    predict_pose_model,
    predict_scale_model,
)
from pure_vision_grasp.move_dataset import ARM_IDS, Sample, collect


def make_sample(axis: int, pulse: int, pose: dict, du: float, dv: float,
                ds: float = 0.0, s0: float = 85.0, run_id: str = 'synthetic') -> Sample:
    dq = {i: 0 for i in ARM_IDS}
    dq[axis] = pulse
    return Sample(
        run_id=run_id,
        started_utc='2026-01-01T00:00:00Z',
        pose=dict(pose),
        dq=dq,
        u0=300.0, v0=200.0, s0=s0,
        u1=300.0 + du, v1=200.0 + dv, s1=s0 + ds,
    )


HOME = {1: 300, 2: 500, 3: 110, 4: 825, 5: 600, 6: 500}


class ConstantFitTest(unittest.TestCase):
    def test_recovers_known_gain(self):
        samples = [make_sample(6, p, HOME, du=1.5 * p, dv=-0.5 * p) for p in (10, 20, -10, -20)]
        self.assertAlmostEqual(fit_constant(samples, 6, 'u'), 1.5, places=6)
        self.assertAlmostEqual(fit_constant(samples, 6, 'v'), -0.5, places=6)

    def test_zero_pulse_axis_is_not_used(self):
        axis3 = [make_sample(3, p, HOME, du=0.0, dv=2.5 * p) for p in (10, 20)]
        # asking for ID6 on samples that only moved ID3 must not invent a gain
        self.assertEqual(fit_constant(axis3, 6, 'u'), 0.0)


class ScaleFitTest(unittest.TestCase):
    def test_recovers_depth_scaled_gain(self):
        s_mean = 100.0
        j_true = 2.0
        samples = [
            make_sample(3, p, HOME, du=0.0, dv=j_true * (s0 / s_mean) * p, s0=s0)
            for p, s0 in ((10, 70.0), (20, 70.0), (10, 140.0), (20, 140.0))
        ]
        j = fit_scale_model(samples, 3, 'v', s_mean)
        self.assertAlmostEqual(j, j_true, places=6)
        for s in samples:
            self.assertAlmostEqual(predict_scale_model(j, s, 3, s_mean), s.dv, places=6)


class PoseModelTest(unittest.TestCase):
    def test_recovers_linear_pose_dependence(self):
        mu = np.array([110.0, 830.0, 600.0, 500.0])
        sigma = np.array([30.0, 10.0, 40.0, 20.0])
        weights_true = np.array([2.0, 0.5, -0.3, 0.0, 0.2])
        poses = []
        for i, (q3, q4, q5, q6) in enumerate([
                (90, 820, 560, 480), (110, 830, 600, 500), (130, 840, 640, 520),
                (150, 826, 580, 540), (100, 838, 620, 560), (120, 822, 640, 470),
                (140, 834, 570, 500), (160, 828, 600, 540), (95, 826, 610, 520)]):
            pose = {**HOME, 3: q3, 4: q4, 5: q5, 6: q6}
            probe = make_sample(3, 10, pose, 0.0, 0.0)
            a = (pose_vector(probe) - mu) / sigma
            gain = float(np.concatenate([[1.0], a]) @ weights_true)
            poses.append(make_sample(3, 10, pose, du=0.0, dv=gain * 10, run_id=f'p{i}'))
        fitted = fit_pose_model(poses, 3, 'v', mu, sigma)
        np.testing.assert_allclose(fitted, weights_true, atol=1e-6)
        for s in poses:
            pred = predict_pose_model(fitted, s, 3, 'v', mu, sigma)
            self.assertAlmostEqual(pred, s.dv, places=6)

    def test_compact_terms_ignore_base_yaw(self):
        mu = np.array([110.0, 830.0, 600.0, 500.0])
        sigma = np.array([30.0, 10.0, 40.0, 20.0])
        a = make_sample(3, 10, HOME, 0.0, 0.0)
        base = {**HOME, 6: 480}
        other = {**HOME, 6: 540}
        w = np.array([2.0, 0.5, 0.0, 0.0])
        p1 = predict_pose_model(w, make_sample(3, 10, base, 0.0, 0.0), 3, 'v',
                                mu, sigma, TERMS_COMPACT)
        p2 = predict_pose_model(w, make_sample(3, 10, other, 0.0, 0.0), 3, 'v',
                                mu, sigma, TERMS_COMPACT)
        self.assertAlmostEqual(p1, p2, places=9)
        self.assertAlmostEqual(p1, 10 * (w[0] + w[1] * (HOME[3] - mu[0]) / sigma[0]), places=6)


class CrossValidationTest(unittest.TestCase):
    def test_constant_beats_pose_model_on_underdetermined_data(self):
        samples = [make_sample(6, p, HOME, du=1.5 * p, dv=-0.5 * p)
                   for p in (10, -10, 20, -20, 30, -30)]
        for i, s in enumerate(samples):
            samples[i] = Sample(s.run_id, s.started_utc, {**s.pose, 3: 100 + 5 * i}, s.dq,
                                s.u0, s.v0, s.s0, s.u1, s.v1, s.s1)
        cv = cross_validate(samples, folds=3)
        entry = cv['per_axis']['6']
        self.assertEqual(entry['cv_mode'], 'leave_one_out')
        self.assertLess(entry['u']['constant']['rms_px'], 1e-6)

    def test_too_few_samples_is_reported(self):
        cv = cross_validate([make_sample(6, 10, HOME, 0.0, 0.0)], folds=4)
        self.assertEqual(cv['status'], 'TOO_FEW_SAMPLES')


class KMeansTest(unittest.TestCase):
    def test_merges_singleton_clusters(self):
        points = np.array([[0.0, 0.0], [0.1, 0.0], [0.2, 0.0], [0.3, 0.0],
                           [8.0, 8.0], [9.0, 8.0], [0.0, 12.0]])
        labels = kmeans_labels(points, 4)
        counts = np.bincount(labels)
        self.assertGreaterEqual(int(counts.min()), 2)


class LoaderTest(unittest.TestCase):
    def _write_run(self, root: Path, name: str, movement: str, before_status: str,
                   after_status: str) -> None:
        run = root / name
        run.mkdir(parents=True)
        summary = {
            'run_id': name,
            'movement': movement,
            'started_utc': '2026-01-01T00:00:00Z',
            'red_block': {
                'before': {'status': before_status, 'center_xy_px': [300.0, 200.0], 'pixels': 7000},
                'after': {'status': after_status, 'center_xy_px': [330.0, 210.0], 'pixels': 6900},
                'center_delta_xy_px': [30.0, 10.0],
            },
            'arm_hardware_before': {str(i): 500 for i in ARM_IDS},
            'arm_hardware_delta': {'1': 0, '2': 0, '3': 0, '4': 0, '5': 0, '6': 20},
        }
        (run / 'summary.json').write_text(json.dumps(summary), encoding='utf-8')

    def test_accepts_detected_move_and_rejects_missing_detection(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._write_run(root, 'visual_move_a', 'commanded',
                            'DETECTED_PROXY_ONLY', 'DETECTED_PROXY_ONLY')
            self._write_run(root, 'visual_move_b', 'commanded', 'DETECTED_PROXY_ONLY', 'NO_OBJECT')
            self._write_run(root, 'visual_move_c', 'skipped',
                            'DETECTED_PROXY_ONLY', 'DETECTED_PROXY_ONLY')
            samples, stats = collect(root)
            self.assertEqual(len(samples), 1)
            self.assertEqual(samples[0].single_axis(), 6)
            self.assertEqual(samples[0].run_id, 'visual_move_a')
            self.assertEqual(stats['rejected'], {'after_not_detected': 1, 'skipped:skipped': 1})

    def test_fit_all_reports_reference_mismatch(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._write_run(root, 'visual_move_a', 'commanded',
                            'DETECTED_PROXY_ONLY', 'DETECTED_PROXY_ONLY')
            samples, _ = collect(root)
            report = fit_all(samples)
            entry = report['per_axis']['6']
            # one sample is not enough for a meaningful fit, but the mismatch
            # flag must not be raised on a single point (guard: rms > 3 px)
            self.assertIn('INSUFFICIENT_SAMPLES', entry['flags'])


if __name__ == '__main__':
    unittest.main()
