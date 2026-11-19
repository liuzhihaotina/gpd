#!/usr/bin/env python3
"""Pure geometry tests only: no ROS, SSH, or hardware imports."""
import unittest
import numpy as np
from sample_online_orange_object_pose import (
    fit_plane, intersect, largest, measure, orange_mask, project, rays, tangent_axes,
)


class GeometryTests(unittest.TestCase):
    def test_tangent_projection_and_spans_ignore_duplicate_count(self):
        normal = np.array([0., .6, .8])
        p = np.random.default_rng(1).normal(size=(210, 3)) * .01
        basis = tangent_axes(normal)
        q = p - (p @ normal)[:, None] * normal
        np.testing.assert_allclose(q @ normal, 0, atol=1e-15)
        a = np.ptp(q @ basis, axis=0)
        b = np.ptp(np.repeat(q, 4, axis=0) @ basis, axis=0)
        np.testing.assert_allclose(a, b)

    def test_plane_intersection_no_sphere_prior(self):
        ray = np.array([[0.2, 0.1, 1.]])
        normal = np.array([0., 0., 1.])
        hit = intersect(ray, normal, -.3, .04)
        np.testing.assert_allclose(hit, [[.052, .026, .26]])
        np.testing.assert_allclose(-(hit @ normal - .3), .04)

    def test_invalid_intersection(self):
        with self.assertRaises(ValueError):
            intersect(np.array([[1., 0., 0.]]), np.array([0., 0., 1.]), -.3, .01)
        with self.assertRaises(ValueError):
            intersect(np.array([[0., 0., 1.]]), np.array([0., 0., 1.]), .3, .01)

    def test_distorted_projection_roundtrip(self):
        K = np.array([[500., 0., 320.], [0., 510., 240.], [0., 0., 1.]])
        pixels = np.array([[110., 100.], [520., 330.]])
        D = [.06, -.01, .001, -.002, 0.]
        r = rays(pixels, K, D)
        u, v, valid = project(r*.3, K, D, 640, 480)
        self.assertTrue(valid.all())
        np.testing.assert_allclose(np.column_stack((u, v)), pixels)

    def test_plane_fit(self):
        rng = np.random.default_rng(3)
        xy = rng.uniform(-.1, .1, (1500, 2))
        p = np.column_stack((xy, .31 + rng.normal(0, .0002, len(xy))))
        n, d, rms, fraction = fit_plane(p)
        self.assertGreater(n[2], .99)
        self.assertLess(abs(d + .31), .001)
        self.assertLess(rms, .001)
        self.assertGreater(fraction, .99)

    def test_flattened_target_height_is_not_diameter(self):
        # Synthetic oblate ellipsoid: horizontal/vertical axes differ. Values
        # are test fixture geometry, not object-size inputs to measure().
        h, w = 240, 320
        K = np.array([[500., 0., 160.], [0., 500., 120.], [0., 0., 1.]])
        yy, xx = np.indices((h, w))
        ray = rays(np.column_stack((xx.ravel(), yy.ravel())), K, [])
        center = np.array([0., 0., .28])
        axes = np.array([.035, .030, .020])
        A = np.sum((ray / axes)**2, axis=1)
        B = -2 * np.sum(ray * center / axes**2, axis=1)
        C = np.sum((center / axes)**2) - 1
        discriminant = B**2 - 4*A*C
        visible = discriminant >= 0
        scale = np.full(len(ray), .30)
        scale[visible] = (-B[visible] - np.sqrt(discriminant[visible])) / (2*A[visible])
        points = ray * scale[:, None]
        rgb = np.full((h*w, 3), 180, np.uint8)
        rgb[visible] = [220, 130, 30]
        result, _ = measure(rgb.reshape(h, w, 3), points, K)
        self.assertAlmostEqual(result['observed_top_height_m'], .04, delta=.003)
        self.assertGreater(min(result['apparent_silhouette_spans_at_half_height_m']),
                           result['observed_top_height_m'] + .01)
        self.assertNotIn('estimated_radius_m', result)
        self.assertNotIn('estimated_diameter_m', result)

    def test_orange_and_largest(self):
        rgb = np.zeros((30, 40, 3), np.uint8)
        rgb[5:20, 5:20] = [220, 130, 30]
        rgb[24:26, 35:37] = [220, 130, 30]
        self.assertEqual(int(orange_mask(rgb).sum()), 225)
        self.assertEqual(int(largest(np.zeros((3, 3), bool)).sum()), 0)


if __name__ == '__main__':
    unittest.main()
