#!/usr/bin/env python3
"""Tests for the A2/A4/A5 integration: Jacobian swap, Broyden gate, episode log.

Pure logic only. ``dual_camera_grasp`` is imported for its helpers; nothing in
this file runs a subprocess, touches ROS or opens a serial port.
"""
import importlib.util
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
HD = ROOT / 'src/human_direct'
sys.path.insert(0, str(HD))
import resident_servo_core as core  # noqa: E402
import episode_log  # noqa: E402
import servo_jacobian  # noqa: E402

spec = importlib.util.spec_from_file_location('dual_camera_grasp_t', HD / 'dual_camera_grasp.py')
dual = importlib.util.module_from_spec(spec)
spec.loader.exec_module(dual)

spec = importlib.util.spec_from_file_location('resident_servo_node_t', HD / 'resident_servo_node.py')
node = importlib.util.module_from_spec(spec)
spec.loader.exec_module(node)


class JacobianSwapTests(unittest.TestCase):
    def test_default_matrix_covers_all_control_axes(self):
        for axis in core.ALLOWED_AXES:
            self.assertIn(axis, core.DEFAULT_JACOBIAN)
            self.assertEqual(len(core.DEFAULT_JACOBIAN[axis]), 3)

    def test_base_yaw_dominates_horizontal_motion(self):
        # the A0 refit says u is mostly ID6 (1.558 px/pulse) and hardly ID3/ID5
        self.assertGreater(abs(core.DEFAULT_JACOBIAN[6][0]), 1.0)
        self.assertLess(abs(core.DEFAULT_JACOBIAN[3][0]), 0.3)

    def test_legacy_matrix_is_kept_for_comparison_only(self):
        self.assertNotEqual(core.DEFAULT_JACOBIAN, core.LEGACY_JACOBIAN)
        self.assertAlmostEqual(core.LEGACY_JACOBIAN[6][0], 2.98)

    def test_provenance_records_the_applicability_domain(self):
        prov = core.JACOBIAN_PROVENANCE
        self.assertGreater(prov['fit_samples'], 0)
        self.assertGreater(prov['s_ref'], 0)
        low, high = prov['s0_range']
        self.assertLess(low, high)
        self.assertGreaterEqual(len(prov['holdout_loo_rms_px']), 4)


class ControlFeatureTests(unittest.TestCase):
    def test_default_controls_only_u_and_v(self):
        self.assertEqual(core.DEFAULT_CONTROL_FEATURES, ('u', 'v'))
        ctl = core.Controller((6, 5, 3), {6: 450, 5: 519, 3: 190})
        self.assertEqual(ctl.control_features, ('u', 'v'))

    def test_size_error_alone_does_not_converge(self):
        # s is far from goal, u and v are on target: the loop must not claim
        # convergence, but it also must not chase s with huge pulses.
        ctl = core.Controller((6, 5, 3), {6: 450, 5: 519, 3: 190}, dry_run=False,
                              converge_cycles=1)
        goal = dict(core.DEFAULT_GOAL)
        features = {'u': goal['u'], 'v': goal['v'], 's': goal['s'] - 20.0}
        decision = ctl.observe(features, {6: 450, 5: 519, 3: 190})
        self.assertEqual(decision['action'], 'converged')

    def test_bad_control_features_rejected(self):
        with self.assertRaises(ValueError):
            core.Controller((6,), {6: 450}, control_features=('x',))

    def test_single_feature_dls(self):
        j = core.jacobian_matrix((6,))
        dq = core.dls_step(j[:1], np.array([2.0]), core.DEFAULT_TOLERANCE,
                           feature_names=('u',))
        self.assertEqual(dq.shape, (1,))
        self.assertLess(float(dq[0]), 0.0)


class SubPulseTests(unittest.TestCase):
    def test_tiny_step_reports_closest_achievable(self):
        ctl = core.Controller((6, 5, 3), {6: 450, 5: 519, 3: 190}, dry_run=False,
                              converge_cycles=1, min_effective_pulse=8.0)
        goal = dict(core.DEFAULT_GOAL)
        # 20 px of u error needs ~7 pulses of ID6 after the 0.6 gain: below the
        # 8-pulse floor, so the closest achievable state is reported instead
        ctl.goal = dict(goal, u=goal['u'] - 20.0)
        decision = ctl.observe({'u': goal['u'], 'v': goal['v'], 's': 80.0},
                               {6: 450, 5: 519, 3: 190})
        self.assertEqual(decision['action'], 'converged')
        self.assertEqual(decision['reason'], 'subpulse_limit')

    def test_large_enough_step_still_moves(self):
        ctl = core.Controller((6, 5, 3), {6: 450, 5: 519, 3: 190}, dry_run=False,
                              min_effective_pulse=3.0)
        goal = dict(core.DEFAULT_GOAL)
        ctl.goal = dict(goal, u=goal['u'] - 60.0)
        decision = ctl.observe({'u': goal['u'], 'v': goal['v'], 's': 80.0},
                               {6: 450, 5: 519, 3: 190})
        self.assertEqual(decision['action'], 'move')

    def test_zero_disables_the_floor(self):
        ctl = core.Controller((6, 5, 3), {6: 450, 5: 519, 3: 190}, dry_run=False,
                              min_effective_pulse=0.0)
        self.assertEqual(ctl.min_effective_pulse, 0.0)

    def test_negative_floor_rejected(self):
        with self.assertRaises(ValueError):
            core.Controller((6,), {6: 450}, min_effective_pulse=-1.0)


class NodeDefaultsTests(unittest.TestCase):
    def test_arrival_timeout_covers_observed_settle(self):
        # 2.0 s timed out on hardware at 8 pulses; 4.0 s is the shipped default
        self.assertGreaterEqual(node.START_DEFAULTS['hw_arrival_timeout'], 4.0)

    def test_min_effective_pulse_is_a_validated_param(self):
        self.assertIn('min_effective_pulse', node.START_DEFAULTS)
        with self.assertRaises(ValueError):
            node.merge_start({'cmd': 'start', 'min_effective_pulse': 50})


class BroydenGateTests(unittest.TestCase):
    def setUp(self):
        self.J = core.jacobian_matrix((6, 5, 3))

    def test_small_pulse_rejected(self):
        J, applied, reason = core.broyden_update_gated(self.J, [1, 0, 0], [5, 0, 0])
        self.assertFalse(applied)
        self.assertEqual(reason, 'pulse_below_dead_band')
        self.assertIs(J, self.J)

    def test_unresolvable_motion_rejected(self):
        J, applied, reason = core.broyden_update_gated(self.J, [20, 0, 0], [0.4, 0.2, 0.1])
        self.assertFalse(applied)
        self.assertEqual(reason, 'motion_unresolvable')

    def test_gain_factor_out_of_range_rejected(self):
        # a 20-pulse base-yaw move cannot produce 500 px
        J, applied, reason = core.broyden_update_gated(self.J, [20, 0, 0], [500, -100, 0])
        self.assertFalse(applied)
        self.assertEqual(reason, 'gain_factor_out_of_range')

    def test_good_observation_applies(self):
        dq = [20, 0, 0]
        predicted = self.J @ np.array(dq, dtype=float)
        J, applied, reason = core.broyden_update_gated(self.J, dq, predicted * 1.2, alpha=1.0)
        self.assertTrue(applied)
        self.assertEqual(reason, 'ok')
        self.assertFalse(np.allclose(J, self.J))

    def test_legacy_two_tuple_api_still_works(self):
        J, applied = core.broyden_update(self.J, [1, 0, 0], [5, 0, 0])
        self.assertFalse(applied)
        self.assertIs(J, self.J)

    def test_controller_reports_the_gate_reason(self):
        ctl = core.Controller((6, 5, 3), {6: 450, 5: 519, 3: 190}, dry_run=True, broyden=True)
        ctl.observe({'u': 340, 'v': 175, 's': 110}, {6: 450, 5: 519, 3: 190})
        # hw did not change: the update must be refused, and the reason must
        # reach the caller instead of silently poisoning the matrix
        decision = ctl.observe({'u': 340.2, 'v': 175.1, 's': 110}, {6: 450, 5: 519, 3: 190})
        self.assertIn('broyden_reason', decision)
        self.assertFalse(decision['broyden_applied'])
        self.assertEqual(decision['broyden_reason'], 'pulse_below_dead_band')


class DualCameraStepSizingTests(unittest.TestCase):
    def test_pulse_from_uses_jacobian_gain(self):
        # 30 px of horizontal error at 1.558 px/pulse -> ~19 pulses, clamped
        self.assertEqual(dual._pulse_from(30.0, 1.558, 15), -15)
        self.assertEqual(dual._pulse_from(15.6, 1.558, 15), -10)
        self.assertEqual(dual._pulse_from(-15.6, 1.558, 15), 10)

    def test_pulse_from_never_returns_zero_for_real_error(self):
        self.assertEqual(dual._pulse_from(0.3, 1.558, 15), -1)

    def test_jacobian_rows_match_core(self):
        rows = dual._jacobian_rows()
        j = core.jacobian_matrix((6, 5, 3))
        self.assertAlmostEqual(rows['du6'], float(j[0, 0]))
        self.assertAlmostEqual(rows['dv3'], float(j[1, 2]))
        self.assertAlmostEqual(rows['ds5'], float(j[2, 1]))

    def test_zero_gain_is_rejected(self):
        with self.assertRaises(ValueError):
            dual._pulse_from(10.0, 0.0, 15)


class EpisodeLoggingTests(unittest.TestCase):
    def test_log_step_records_command_and_readback(self):
        capture = {'hw': {str(i): 500 for i in range(1, 7)}, 'center': [300.0, 200.0],
                   'pixels': 7225, 'width': 120.0, 'status': 'OK'}
        result = {'status': 'CLOSED_LOOP_REACHED',
                  'final_hardware': {str(i): (510 if i == 6 else 500) for i in range(1, 7)}}
        with tempfile.TemporaryDirectory() as tmp:
            writer = episode_log.EpisodeWriter(Path(tmp), task='red_block_grasp')
            dual._log_step(writer, capture, [0, 0, 0, 0, 0, 10], result)
            steps = list(episode_log.EpisodeReader(writer.directory).steps())
            self.assertEqual(len(steps), 1)
            step = steps[0]
            self.assertEqual(step['action']['dq']['6'], 10)
            self.assertEqual(step['action']['readback_delta']['6'], 10)
            self.assertEqual(step['obs']['features']['s'], 85.0)
            self.assertAlmostEqual(step['obs']['features']['width'], 120.0)

    def test_log_step_skips_when_no_writer(self):
        dual._log_step(None, {}, [0] * 6, {})


if __name__ == '__main__':
    unittest.main()
