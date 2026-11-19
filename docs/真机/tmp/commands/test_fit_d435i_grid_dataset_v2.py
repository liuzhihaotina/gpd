#!/usr/bin/env python3
"""Synthetic math regression; no ROS, camera, or motion."""
import unittest
import numpy as np
from fit_d435i_grid_dataset_v2 import fit_model, center_from_silhouette


class GridFitTests(unittest.TestCase):
    def test_similarity_column_rotation(self):
        source = np.array([[0, 0], [.1, 0], [0, .1], [.2, .1], [.1, -.1]])
        angle = .31
        rotation = np.array([[np.cos(angle), -np.sin(angle)],
                             [np.sin(angle), np.cos(angle)]])
        matrix, translation = 1.12*rotation, np.array([.03, -.06])
        truth = source @ matrix.T+translation
        fitted, shift = fit_model(source, truth, 'similarity')
        np.testing.assert_allclose(fitted, matrix, atol=1e-12)
        np.testing.assert_allclose(shift, translation, atol=1e-12)
        np.testing.assert_allclose(source @ fitted.T+shift, truth, atol=1e-12)

    def test_affine_and_translation(self):
        source = np.array([[0, 0], [.1, 0], [0, .1], [.1, .1]])
        for kind, matrix in [('affine', np.array([[1.1, .2], [-.1, .95]])),
                             ('translation', np.eye(2))]:
            shift = np.array([.05, .002])
            fitted, t = fit_model(source, source @ matrix.T+shift, kind)
            np.testing.assert_allclose(fitted, matrix, atol=1e-12)
            np.testing.assert_allclose(t, shift, atol=1e-12)

    def test_plane_sign_and_center_height(self):
        # Plane z=.2; top z=.17, center z=.185 (not .155).
        mask = np.ones((20, 20), bool)
        depth = np.full(mask.shape, .17)
        K = np.array([[600., 0, 9.5], [0, 600., 9.5], [0, 0, 1]])
        for normal, d in [(np.array([0., 0, 1]), -.2),
                          (np.array([0., 0, -1]), .2)]:
            center, height, count, pixel = center_from_silhouette(mask, depth, K, normal, d)
            np.testing.assert_allclose(center, [0, 0, .185], atol=1e-12)
            self.assertAlmostEqual(height, .03)
            self.assertEqual(count, 400)
        # Missing depth on left must not shift full RGB centroid.
        depth[:, :5] = 0
        center, _, _, _ = center_from_silhouette(mask, depth, K, np.array([0., 0, -1]), .2)
        self.assertAlmostEqual(center[0], 0)

    def test_degenerate_points_rejected(self):
        source = np.array([[0., 0], [1, 0], [2, 0]])
        with self.assertRaises(ValueError):
            fit_model(source, source, 'similarity')


if __name__ == '__main__':
    unittest.main()
