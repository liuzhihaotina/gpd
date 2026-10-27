"""Tests for the controller-side Jacobian, geometry chain and episode log."""
from __future__ import annotations

import json
import math
import tempfile
import unittest
from pathlib import Path

import numpy as np

from pure_vision_grasp.episode import (EpisodeError, EpisodeReader, EpisodeWriter,
                                       list_episodes)
from pure_vision_grasp.geometry import (compose, intrinsics, invert,
                                        look_down_transform, pixel_scale_px_per_m,
                                        pixel_to_ray, point_at_height, project)
from pure_vision_grasp.jacobian import (ImageJacobian, evaluate_on_moves,
                                        quantise_pulses)

from test_jacobian_fit import HOME, make_sample


class QuantiseTest(unittest.TestCase):
    def test_rounds_to_minimum_step_and_keeps_sign(self):
        out = quantise_pulses({3: 3.0, 4: -14.0, 5: 0.0, 6: 25.0}, min_step=10)
        self.assertEqual(out, {3: 10, 4: -10, 5: 0, 6: 30})

    def test_default_rounds_to_whole_pulses(self):
        # the archive shows 8-12 pulse moves do move: no hard 10-pulse dead band
        self.assertEqual(quantise_pulses({3: 2.4, 4: -7.6}), {3: 2, 4: -8})

    def test_never_collapses_nonzero_request(self):
        self.assertEqual(quantise_pulses({3: 0.2}, min_step=10)[3], 10)


class JacobianTest(unittest.TestCase):
    def setUp(self):
        self.samples = [make_sample(6, p, HOME, du=1.5 * p, dv=-0.5 * p, s0=100.0)
                        for p in (10, 20, -10, -20)]

    def test_from_samples_recovers_rows(self):
        j = ImageJacobian.from_samples(self.samples, require_all_axes=False)
        np.testing.assert_allclose(j.rows[6], [1.5, -0.5, 0.0], atol=1e-9)
        self.assertAlmostEqual(j.s_ref, 100.0, places=6)

    def test_predict_accumulates_axes(self):
        j = ImageJacobian({3: (0.0, 2.0, 0.0), 4: (0.0, -2.0, 0.0),
                           5: (0.0, 1.0, 0.0), 6: (1.5, -0.5, 0.0)}, s_ref=100.0)
        out = j.predict({3: 10, 6: 20})
        np.testing.assert_allclose(out[:2], [30.0, 10.0])

    def test_depth_scaling_matches_physical_intuition(self):
        j = ImageJacobian({6: (2.0, 0.0, 0.0)}, s_ref=100.0)
        far = j.predict({6: 10}, s0=50.0)[0]
        near = j.predict({6: 10}, s0=200.0)[0]
        self.assertAlmostEqual(far, 10.0)
        self.assertAlmostEqual(near, 40.0)

    def test_dls_step_moves_against_error_and_is_quantised(self):
        j = ImageJacobian({3: (0.0, 2.5, 0.0), 4: (0.0, -2.5, 0.0),
                           5: (0.0, 1.0, 0.0), 6: (1.5, -0.5, 0.0)}, s_ref=100.0)
        dq = j.dls_step([20.0, 40.0, 0.0], tolerance=[10.0, 10.0, 5.0])
        self.assertTrue(all(float(v).is_integer() for v in dq.values()))
        self.assertLess(dq[3], 0)  # +dv means "block too low", push ID3 negative
        floored = j.dls_step([20.0, 40.0, 0.0], tolerance=[10.0, 10.0, 5.0], min_step=5)
        self.assertTrue(all(value % 5 == 0 for value in floored.values()))

    def test_update_rejects_small_pulse(self):
        j = ImageJacobian.from_samples(self.samples, require_all_axes=False)
        rep = j.update({6: 3}, [10.0, -4.0])
        self.assertFalse(rep['applied'])
        self.assertEqual(rep['reason'], 'pulse_below_dead_band')

    def test_update_rejects_unresolvable_motion(self):
        j = ImageJacobian.from_samples(self.samples, require_all_axes=False)
        rep = j.update({6: 20}, [0.5, 0.2])
        self.assertFalse(rep['applied'])
        self.assertEqual(rep['reason'], 'motion_unresolvable')

    def test_update_improves_prediction(self):
        j = ImageJacobian.from_samples(self.samples, require_all_axes=False)
        dq = {6: 20}
        observed = [39.0, -13.0]           # true gain 1.95 / -0.65 (30% high)
        before = abs(observed[0] - j.predict(dq)[0])
        report = j.update(dq, observed, alpha=1.0)
        self.assertTrue(report['applied'])
        after = abs(observed[0] - j.predict(dq)[0])
        self.assertLess(after, before)

    def test_update_respects_relative_change_limit(self):
        j = ImageJacobian.from_samples(self.samples, require_all_axes=False)
        report = j.update({6: 20}, [500.0, -100.0], alpha=1.0)
        self.assertFalse(report['applied'])
        self.assertEqual(report['reason'], 'gain_factor_out_of_range')

    def test_evaluate_on_moves_predicts_combined_move(self):
        j = ImageJacobian({3: (0.0, 2.0, 0.0), 4: (0.0, -2.0, 0.0),
                           5: (0.0, 1.0, 0.0), 6: (1.5, -0.5, 0.0)}, s_ref=100.0)
        dq = {1: 0, 2: 0, 3: 10, 4: 5, 5: -5, 6: 10}
        du, dv = j.predict(dq)[:2]
        base = make_sample(3, 10, HOME, du=0.0, dv=0.0)
        move = type(base)(base.run_id, base.started_utc, base.pose, dq,
                          300.0, 200.0, 100.0, 300.0 + du, 200.0 + dv, 100.0)
        out = evaluate_on_moves(j, [move])
        self.assertEqual(out['n'], 1)
        self.assertAlmostEqual(out['rms_px'], 0.0, places=6)


class GeometryTest(unittest.TestCase):
    def setUp(self):
        self.k = intrinsics(fx=418.4, fy=418.4, cx=328.5, cy=200.0)
        self.t = look_down_transform(height_m=0.20, yaw_deg=15.0, xy=(0.10, -0.05))
        self.z = 0.0

    def test_projection_roundtrip(self):
        for point in ([0.0, 0.0, 0.0], [0.03, 0.02, 0.0], [-0.04, 0.01, 0.0]):
            cam = np.asarray(point, dtype=float)
            t_inv = invert(self.t)
            cam = (t_inv[:3, :3] @ np.asarray(point) + t_inv[:3, 3])
            u, v = project(cam, self.k)
            back = point_at_height(self.t, u, v, self.k, self.z)
            np.testing.assert_allclose(back[:2], np.asarray(point)[:2], atol=1e-9)

    def test_pixel_ray_is_unit_and_axial(self):
        origin, direction = pixel_to_ray(self.k[0, 2], self.k[1, 2], self.k)
        np.testing.assert_allclose(origin, [0.0, 0.0, 0.0])
        self.assertAlmostEqual(float(np.linalg.norm(direction)), 1.0)
        np.testing.assert_allclose(direction, [0.0, 0.0, 1.0])

    def test_grazing_ray_fails_loudly(self):
        flat = np.eye(4)
        flat[:3, 3] = [0.0, 0.0, 0.20]
        with self.assertRaises(ValueError):
            point_at_height(flat, 320.0, 200.0, self.k, 0.0)

    def test_plane_behind_camera_fails(self):
        with self.assertRaises(ValueError):
            point_at_height(self.t, 320.0, 200.0, self.k, 10.0)

    def test_pixel_scale_is_positive_and_shrinks_with_height(self):
        low = pixel_scale_px_per_m(look_down_transform(0.30), 320.0, 200.0, self.k, 0.0)
        high = pixel_scale_px_per_m(look_down_transform(0.15), 320.0, 200.0, self.k, 0.0)
        self.assertGreater(low, 0.0)
        self.assertGreater(high, low)     # closer camera sees more pixels per metre

    def test_compose_and_invert(self):
        t1 = look_down_transform(0.2)
        t2 = np.eye(4)
        t2[:3, 3] = [0.01, 0.0, 0.0]
        np.testing.assert_allclose(compose(t1, invert(t1)), np.eye(4), atol=1e-12)
        np.testing.assert_allclose(invert(compose(t1, t2)), compose(invert(t2), invert(t1)),
                                   atol=1e-12)


class EpisodeTest(unittest.TestCase):
    def _writer(self, tmp):
        return EpisodeWriter(Path(tmp), task='red_block_grasp',
                             meta={'operator': 'test', 'calibration': 'factory_68'})

    def test_roundtrip_and_summary(self):
        with tempfile.TemporaryDirectory() as tmp:
            writer = self._writer(tmp)
            writer.add_step(100.0, {'hw': {str(i): 500 for i in range(1, 7)},
                                    'features': {'u': 300.0, 'v': 200.0, 's': 85.0}},
                            {'dq': {str(i): 0 for i in range(1, 7)}, 'source': 'probe'},
                            reward=0.0)
            frame = writer.write_frame(0, b'\x89PNG\r\n', suffix='.png')
            writer.add_step(101.5, {'hw': {str(i): 510 for i in range(1, 7)},
                                    'features': {'u': 310.0, 'v': 200.0, 's': 85.0}},
                            {'dq': {str(i): (10 if i == 6 else 0) for i in range(1, 7)},
                             'source': 'probe'}, reward=1.0, done=True)
            summary = writer.summary()
            self.assertEqual(summary['steps'], 2)
            self.assertTrue(summary['terminal'])
            self.assertAlmostEqual(summary['reward_sum'], 1.0)

            reader = EpisodeReader(writer.directory)
            steps = list(reader.steps())
            self.assertEqual(len(steps), 2)
            self.assertEqual(steps[1]['action']['dq']['6'], 10)
            self.assertEqual(len(frame['sha256']), 64)
            self.assertTrue((writer.directory / frame['path']).exists())
            self.assertEqual(len(list_episodes(tmp)), 1)

    def test_rejects_non_monotonic_time(self):
        with tempfile.TemporaryDirectory() as tmp:
            writer = self._writer(tmp)
            writer.add_step(100.0, {'hw': {str(i): 500 for i in range(1, 7)}},
                            {'source': 'probe'})
            with self.assertRaises(EpisodeError):
                writer.add_step(100.0, {'hw': {str(i): 500 for i in range(1, 7)}},
                                {'source': 'probe'})

    def test_rejects_missing_servo_id(self):
        with tempfile.TemporaryDirectory() as tmp:
            writer = self._writer(tmp)
            with self.assertRaises(EpisodeError):
                writer.add_step(100.0, {'hw': {'1': 500}}, {'source': 'probe'})

    def test_rejects_unknown_action_source(self):
        with tempfile.TemporaryDirectory() as tmp:
            writer = self._writer(tmp)
            with self.assertRaises(EpisodeError):
                writer.add_step(100.0, {'hw': {str(i): 500 for i in range(1, 7)}},
                                {'source': 'telepathy'})

    def test_reader_rejects_step_gap(self):
        with tempfile.TemporaryDirectory() as tmp:
            writer = self._writer(tmp)
            writer.add_step(100.0, {'hw': {str(i): 500 for i in range(1, 7)}},
                            {'source': 'probe'})
            path = writer.directory / 'steps.jsonl'
            lines = path.read_text(encoding='utf-8').splitlines()
            first = json.loads(lines[0])
            first['step'] = 5
            path.write_text(json.dumps(first) + '\n', encoding='utf-8')
            with self.assertRaises(EpisodeError):
                list(EpisodeReader(writer.directory).steps())


if __name__ == '__main__':
    unittest.main()
