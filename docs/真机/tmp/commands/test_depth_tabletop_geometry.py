#!/usr/bin/env python3
"""Explicit offline tests only; no robot access or motion side effects."""
import unittest
import numpy as np
from audit_depth_tabletop_readonly import audit, fit_support, validate_points, voxel_components


class DepthTests(unittest.TestCase):
    def fixture(self):
        rng = np.random.default_rng(20)
        table = np.column_stack((rng.uniform(-.15, .15, (5000, 2)),
                                 rng.normal(.35, .0002, 5000)))
        a = rng.uniform([-.06, -.01, .30], [-.04, .01, .31], (600, 3))
        b = rng.uniform([.04, -.01, .32], [.06, .01, .33], (600, 3))
        return np.vstack((table, a, b))

    def test_two_objects_no_rgb_or_shape_input(self):
        report, groups = audit(self.fixture())
        self.assertEqual(len(groups), 2)
        self.assertTrue(report['rgb_unused'])
        self.assertFalse(report['grasp_ready'])
        self.assertFalse(report['execution_allowed'])
        self.assertIsNone(report['selected_target_index'])
        heights = sorted(r['observed_height_percentiles_m'][3] for r in report['clusters'])
        np.testing.assert_allclose(heights, [.03, .05], atol=.002)

    def test_plane_sign_object_side(self):
        n, d, rms, fraction = fit_support(self.fixture())
        self.assertLess(d, 0)
        self.assertGreater(-(np.array([0, 0, .30]) @ n+d), .04)
        self.assertLess(rms, .001)
        self.assertGreater(fraction, .6)

    def test_table_only_no_target(self):
        report, groups = audit(self.fixture()[:5000])
        self.assertEqual(groups, [])
        self.assertIsNone(report['selected_target_index'])

    def test_sparse_components_and_separation(self):
        p = np.array([[0, 0, .1], [.001, 0, .1], [.05, 0, .1]])
        components = voxel_components(p, .004, 2)
        self.assertEqual(len(components), 1)
        self.assertEqual(len(components[0]), 2)

    def test_duplicate_count_does_not_change_visible_spans(self):
        r1, _ = audit(self.fixture())
        r2, _ = audit(np.repeat(self.fixture(), 2, axis=0))
        a = sorted(x['visible_spans_camera_m'] for x in r1['clusters'])
        b = sorted(x['visible_spans_camera_m'] for x in r2['clusters'])
        np.testing.assert_allclose(a, b)

    def test_invalid_parameters(self):
        for voxel in (float('nan'), 0, .02):
            with self.assertRaises(ValueError):
                audit(self.fixture(), voxel=voxel)
        with self.assertRaises(ValueError):
            audit(self.fixture(), height_min=.001)
        with self.assertRaises(ValueError):
            audit(np.zeros((5, 3)))
        with self.assertRaises(ValueError):
            validate_points(np.zeros((5, 4)))

    def test_degenerate_plane_rejected(self):
        line = np.column_stack((np.linspace(-.1, .1, 1500),
                                 np.zeros(1500), np.full(1500, .35)))
        with self.assertRaises(ValueError):
            audit(line)


if __name__ == '__main__':
    unittest.main()
