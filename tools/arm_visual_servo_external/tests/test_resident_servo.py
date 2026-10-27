#!/usr/bin/env python3
"""Offline tests for resident_servo_core / resident_servo_node helpers.

Never constructs ResidentServo or calls main('serve'): those touch ROS and can
publish servo commands. Only pure logic, a simulated linear plant and archived
images are used.
"""
import importlib.util
import json
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
HD = ROOT / 'src/human_direct'
sys.path.insert(0, str(HD))
import resident_servo_core as core  # noqa: E402

spec = importlib.util.spec_from_file_location('resident_servo_node_t', HD / 'resident_servo_node.py')
node = importlib.util.module_from_spec(spec)
spec.loader.exec_module(node)
spec = importlib.util.spec_from_file_location('red_block_t', HD / 'capture_red_block_rgb.py')
red = importlib.util.module_from_spec(spec)
spec.loader.exec_module(red)

ARCHIVE = ROOT / 'data/tmp/dual_grasp_20261025_225553_auto1/result.json'


def synthetic(cx, cy, half, shape=(400, 640)):
    rgb = np.full(shape + (3,), 200, dtype=np.uint8)
    rgb[int(cy - half):int(cy + half), int(cx - half):int(cx + half)] = (200, 30, 30)
    return rgb


class Plant:
    """Linear image plant f = f0 + J (q - q0) with servo lag/deadband."""

    def __init__(self, J, q0, f0, follow=0.93, deadband=2):
        self.J, self.q0, self.f0 = np.array(J, float), dict(q0), np.array(f0, float)
        self.hw = dict(q0)
        self.follow, self.deadband = follow, deadband

    def command(self, targets):
        for axis, target in targets.items():
            err = target - self.hw[axis]
            if abs(err) > self.deadband:
                self.hw[axis] += int(round(err * self.follow))

    def features(self, axes):
        dq = np.array([self.hw[a] - self.q0[a] for a in axes], float)
        f = self.f0 + self.J @ dq
        return dict(zip(core.FEATURES, f))


class DetectTests(unittest.TestCase):
    def test_synthetic_block(self):
        feat = core.detect_block(synthetic(300, 150, 40))
        self.assertEqual(feat['status'], 'OK')
        self.assertAlmostEqual(feat['u'], 299.5, delta=1.0)
        self.assertAlmostEqual(feat['v'], 149.5, delta=1.0)
        self.assertAlmostEqual(feat['s'], 80.0, delta=2.0)

    def test_lost_and_clipped(self):
        self.assertEqual(core.detect_block(np.full((400, 640, 3), 200, np.uint8))['status'], 'HOLD')
        clipped = core.detect_block(synthetic(30, 150, 30))
        self.assertIn('red_region_clipped_by_image_border', clipped['reasons'])

    def test_rejects_bad_input(self):
        with self.assertRaises(ValueError):
            core.detect_block(np.zeros((10, 10), np.uint8))

    @unittest.skipUnless(ARCHIVE.is_file(), 'archived run missing')
    def test_archived_frames_match_reference_detector(self):
        from PIL import Image
        history = json.loads(ARCHIVE.read_text())['phases']['approach']['history']
        for row in history[:4]:
            path = Path(row['run_dir']) / 'before/raw_rgb.png'
            if not path.is_file():
                self.skipTest('archived image missing')
            rgb = np.asarray(Image.open(path).convert('RGB'))
            ref = red.locate_red(rgb)
            for stride in (1, 2):
                feat = core.detect_block(rgb, stride=stride)
                with self.subTest(path=path.parent.parent.name, stride=stride):
                    self.assertEqual(feat['status'], 'OK')
                    self.assertAlmostEqual(feat['u'], ref['center_xy_px'][0], delta=1.5)
                    self.assertAlmostEqual(feat['v'], ref['center_xy_px'][1], delta=1.5)
                    self.assertAlmostEqual(feat['s'], ref['pixels'] ** .5, delta=2.0)


class ControlLawTests(unittest.TestCase):
    def test_step_reduces_error_on_true_plant(self):
        axes = (6, 5, 3)
        J = core.jacobian_matrix(axes)
        err = core.feature_error({'u': 340, 'v': 170, 's': 120}, core.DEFAULT_GOAL,
                                 core.DEFAULT_TOLERANCE)
        dq = core.dls_step(J, err, core.DEFAULT_TOLERANCE, max_step=50)
        predicted = err + (J @ dq) / np.array([core.DEFAULT_TOLERANCE[n] for n in core.FEATURES])
        self.assertLess(np.abs(predicted).max(), np.abs(err).max())

    def test_forbidden_axes(self):
        for axes in ((1,), (2, 5), (6, 6)):
            with self.subTest(axes=axes), self.assertRaises(ValueError):
                core.Controller(axes, {a: 500 for a in range(1, 7)})

    def test_broyden_rejects_small_step(self):
        J = core.jacobian_matrix((6, 5, 3))
        same, applied = core.broyden_update(J, [1, 0, 0], [5, 0, 0])
        self.assertFalse(applied)
        self.assertIs(same, J)


class ClosedLoopSimulation(unittest.TestCase):
    q0 = {6: 450, 5: 519, 3: 190, 4: 867}

    def run_loop(self, plant_J, f0, *, axes=(6, 5, 3), broyden=False, cycles=60):
        plant = Plant(plant_J, self.q0, f0)
        ctl = core.Controller(axes, {a: self.q0[a] for a in axes}, dry_run=False,
                              broyden=broyden, max_cycles=cycles, max_excursion=150)
        for _ in range(cycles):
            decision = ctl.observe(plant.features(axes), {a: plant.hw[a] for a in axes})
            if decision['action'] in ('converged', 'hold'):
                return decision, ctl.cycle
            if decision['action'] == 'move':
                for axis in decision['targets']:
                    self.assertIn(axis, core.ALLOWED_AXES)
                plant.command(decision['targets'])
        return {'action': 'timeout'}, ctl.cycle

    def test_converges_with_nominal_model(self):
        axes = (6, 5, 3)
        decision, cycles = self.run_loop(core.jacobian_matrix(axes), [293, 130, 104.6])
        self.assertEqual(decision['action'], 'converged', decision)
        self.assertLess(cycles, 25)

    def test_converges_with_30pct_model_error_and_broyden(self):
        axes = (6, 5, 3)
        true_J = core.jacobian_matrix(axes) * np.array([[1.3], [0.75], [1.25]])
        decision, _ = self.run_loop(true_J, [340, 175, 108], broyden=True)
        self.assertEqual(decision['action'], 'converged', decision)

    def test_wrong_sign_holds_instead_of_running_away(self):
        axes = (6, 5, 3)
        true_J = core.jacobian_matrix(axes).copy()
        true_J[0, 0] *= -1  # base yaw reversed
        decision, _ = self.run_loop(true_J, [360, 130, 110])
        self.assertEqual(decision['action'], 'hold')
        self.assertIn(decision['reason'], ('error_diverging', 'excursion_exceeded',
                                           'command_excursion_exceeded', 'max_cycles'))

    def test_dry_run_never_moves(self):
        ctl = core.Controller((6, 5, 3), {6: 450, 5: 519, 3: 190})
        decision = ctl.observe({'u': 340, 'v': 170, 's': 110}, {6: 450, 5: 519, 3: 190})
        self.assertEqual(decision['action'], 'dry_run')
        self.assertNotIn('targets', decision)
        self.assertEqual(ctl.sent, {6: 450, 5: 519, 3: 190})

    def test_axis_not_following_holds(self):
        ctl = core.Controller((6, 5, 3), {6: 450, 5: 519, 3: 190}, dry_run=False, max_lead=10)
        hw = {6: 450, 5: 519, 3: 190}
        reasons = []
        for _ in range(12):
            decision = ctl.observe({'u': 360, 'v': 108, 's': 140.6}, hw)  # hw frozen
            if decision['action'] == 'hold':
                reasons.append(decision['reason'])
                break
        self.assertIn('axis_not_following', reasons)


class StartParamTests(unittest.TestCase):
    def test_default_is_dry_run(self):
        self.assertTrue(node.merge_start({'cmd': 'start'})['dry_run'])

    def test_execute_needs_confirm(self):
        with self.assertRaises(ValueError):
            node.merge_start({'cmd': 'start', 'execute': True})
        self.assertFalse(node.merge_start({'cmd': 'start', 'execute': True,
                                           'confirm': 'yes'})['dry_run'])

    def test_rejects_gripper_unknown_and_out_of_range(self):
        for bad in ({'axes': [1]}, {'axes': [2, 6]}, {'foo': 1}, {'max_step': 50},
                    {'goal': {'u': 1}}, {'tolerance': {'u': 1, 'v': 1, 's': 0}}):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                node.merge_start(bad)

    def test_ctl_request_builder(self):
        spec = importlib.util.spec_from_file_location('resident_ctl_t', HD / 'resident_servo_ctl.py')
        ctl = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(ctl)

        class A:
            param = ['gain=0.3']
            axes = '6,5'
            goal = None
            execute = False
            yes = False
        self.assertEqual(ctl.build_start_request(A),
                         {'cmd': 'start', 'gain': 0.3, 'axes': [6, 5]})
        A.execute = True
        with self.assertRaises(SystemExit):
            ctl.build_start_request(A)


if __name__ == '__main__':
    unittest.main()
