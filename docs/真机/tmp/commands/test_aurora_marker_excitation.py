#!/usr/bin/env python3
"""Explicit pure numeric tests; never import robot control modules."""
import unittest
import numpy as np
from inspect_aurora_marker_excitation_readonly import (
    excitation, inspect, marker_pose, pose_matrix, rotation_angle, rotation_vector,
)


def transform(r, t):
    T = np.eye(4)
    T[:3, :3] = rotation_vector(r)
    T[:3, 3] = t
    return T


class ExcitationTests(unittest.TestCase):
    def test_quaternion_and_rodrigues_agree(self):
        angle = .4
        p = pose_matrix([1, 2, 3, np.cos(angle/2), 0, np.sin(angle/2), 0])
        np.testing.assert_allclose(p[:3, :3], rotation_vector([0, angle, 0]), atol=1e-12)
        np.testing.assert_allclose(p[:3, 3], [1, 2, 3])

    def test_axis_conjugation_preserves_angle(self):
        R = rotation_vector([.07, .04, -.1])
        X = rotation_vector([-.4, 1., .2])
        self.assertAlmostEqual(rotation_angle(R), rotation_angle(X.T@R@X), places=10)

    def test_one_rotation_axis_is_rank_deficient(self):
        E = [transform([0, a, 0], [0, 0, 0]) for a in (0, .08, .16)]
        result = excitation(E)
        self.assertEqual(result['translation_linear_system_rank'], 2)
        self.assertIsNone(result['condition_number'])
        self.assertFalse(result['dataset_ready_for_calibration'])

    def test_two_axes_have_full_rank_but_not_authorization(self):
        E = [transform([0, 0, 0], [0, 0, 0]),
             transform([0, .08, 0], [0, 0, .01]),
             transform([0, 0, .06], [.01, 0, .01])]
        result = excitation(E)
        self.assertEqual(result['translation_linear_system_rank'], 3)
        self.assertFalse(result['dataset_ready_for_calibration'])

    def test_known_handeye_fixed_marker_consistency(self):
        hand = transform([.3, -.2, .1], [.02, -.03, .04])
        board = transform([.1, .3, .2], [.15, .02, .5])
        ends = [transform([0, 0, 0], [0, 0, 0]),
                transform([0, .08, 0], [0, 0, .01]),
                transform([0, .08, .06], [.01, 0, .01])]
        samples = []
        for E in ends:
            C = np.linalg.inv(hand)@np.linalg.inv(E)@board
            samples.append({'endpoint': E, 'marker_branches': [C, C], 'branch_rms_px': [.1, .1]})
        r = inspect(samples, hand)
        for pair in r['pairwise']:
            case = pair['branch_cases'][0]
            self.assertLess(case['fixed_marker_position_difference_m'], 1e-12)
            self.assertLess(case['fixed_marker_rotation_difference_deg'], 1e-5)
            self.assertLess(case['robot_marker_angle_gap_deg'], 1e-9)

    def test_invalid_inputs(self):
        for p in ([0]*7, [0, 0, 0, 1, 0, 0, float('nan')]):
            with self.assertRaises(ValueError):
                pose_matrix(p)
        with self.assertRaises(ValueError):
            rotation_vector([1, 2])
        with self.assertRaises(ValueError):
            marker_pose({'rvec': [0, 0, 0], 'tvec_m': [0, 0, -.1]})
        with self.assertRaises(ValueError):
            excitation([np.eye(4)])


if __name__ == '__main__':
    unittest.main()
