"""Pure NumPy tests for tabletop plane/cluster/OBB geometry. No robot I/O."""
import math
import tempfile
import unittest
from pathlib import Path

import numpy as np

from arm_visual_servo_external.vision.object_geometry import (
    analyze_cloud,
    fit_obb,
    fit_plane_ransac,
    min_area_rectangle,
    project_camera_points,
    read_pcd_xyz,
    select_target_row,
)


def table_and_box(seed=0):
    rng = np.random.default_rng(seed)
    xy = rng.uniform(-0.25, 0.25, (1800, 2))
    table_z = 0.50
    table = np.column_stack([xy, np.full(len(xy), table_z) + rng.normal(0.0, 0.0004, len(xy))])
    width, depth, height = 0.040, 0.030, 0.020
    cx, cy = 0.05, -0.02
    n = 260
    top = np.column_stack([
        rng.uniform(cx - width / 2, cx + width / 2, n),
        rng.uniform(cy - depth / 2, cy + depth / 2, n),
        np.full(n, table_z - height) + rng.normal(0.0, 0.0003, n),
    ])
    m = 80
    sides = np.column_stack([
        np.full(m, cx - width / 2) + rng.normal(0.0, 0.0002, m),
        rng.uniform(cy - depth / 2, cy + depth / 2, m),
        rng.uniform(table_z - height, table_z, m),
    ])
    return np.vstack([table, top, sides]), (cx, cy, width, depth, height)


class PlaneTests(unittest.TestCase):
    def test_ransac_plane_normal_and_inlier_ratio(self):
        pts, _ = table_and_box()
        plane = fit_plane_ransac(pts, threshold=0.0015, iterations=300)
        self.assertIsNotNone(plane)
        self.assertLess(plane.normal_xyz[2], -0.99)
        self.assertGreater(plane.inlier_ratio, 0.70)
        self.assertLess(plane.residual_std_m, 0.001)

    def test_no_plane_for_degenerate_cloud(self):
        self.assertIsNone(fit_plane_ransac(np.zeros((3, 3)), threshold=0.001))


class RectangleTests(unittest.TestCase):
    def test_rotated_rectangle(self):
        theta = math.radians(23.0)
        c, s = math.cos(theta), math.sin(theta)
        corners = np.array([[-0.02, -0.01], [0.02, -0.01], [0.02, 0.01], [-0.02, 0.01]])
        rotated = corners @ np.array([[c, s], [-s, c]])
        rect = min_area_rectangle(rotated)
        # Long axis is selected first; extents may be swapped by angle period.
        self.assertAlmostEqual(max(rect['extents']), 0.04, places=4)
        self.assertAlmostEqual(min(rect['extents']), 0.02, places=4)
        self.assertAlmostEqual(rect['area'], 0.0008, places=6)


class OBBTests(unittest.TestCase):
    def test_box_dimensions_and_center(self):
        pts, (cx, cy, width, depth, height) = table_and_box()
        plane = fit_plane_ransac(pts, threshold=0.0015, iterations=300)
        band = pts[(np.abs(pts[:, 0] - cx) <= width / 2 + 0.001)
                   & (np.abs(pts[:, 1] - cy) <= depth / 2 + 0.001)
                   & (pts[:, 2] < 0.4999)]
        obb = fit_obb(band, plane)
        self.assertIsNotNone(obb)
        self.assertAlmostEqual(obb.long_side_m, width, delta=0.002)
        self.assertAlmostEqual(obb.short_side_m, depth, delta=0.002)
        self.assertAlmostEqual(obb.height_m, height, delta=0.002)
        self.assertAlmostEqual(obb.top_center_xyz[0], cx, delta=0.002)
        self.assertAlmostEqual(obb.top_center_xyz[1], cy, delta=0.002)
        self.assertAlmostEqual(obb.top_center_xyz[2], 0.50 - height, delta=0.002)

    def test_analyze_cloud_selects_object(self):
        pts, _ = table_and_box()
        result = analyze_cloud(
            pts, plane_threshold=0.0015, plane_iterations=300,
            voxel=0.008, min_points=20, min_height=0.003,
            max_height=0.08, max_object_size=0.10,
        )
        self.assertEqual(result['status'], 'OK')
        self.assertEqual(result['cluster_count'], 1)
        self.assertIsNotNone(result['selected'])
        self.assertEqual(result['selected']['obb']['point_count'],
                         result['selected']['point_count'])


class TargetSelectionTests(unittest.TestCase):
    def setUp(self):
        self.pts, _ = table_and_box()
        self.result = analyze_cloud(
            self.pts, plane_threshold=0.0015, plane_iterations=300,
            voxel=0.008, min_points=20, min_height=0.003,
            max_height=0.08, max_object_size=0.10,
        )
        self.k = np.array([[500.0, 0.0, 320.0],
                           [0.0, 500.0, 240.0],
                           [0.0, 0.0, 1.0]])
        obb = self.result['selected']['obb']
        self.top_uv = project_camera_points(
            np.asarray([obb['top_center_xyz']]), self.k)[0]

    def test_seed_inside_top_selects_target(self):
        row, info = select_target_row(
            self.result['clusters'], self.k, seed_uv=self.top_uv)
        self.assertIsNotNone(row)
        self.assertEqual(row['index'], self.result['selected']['index'])
        self.assertTrue(info['seed_inside'])
        self.assertEqual(info['reason'], 'seed_inside_top_rectangle')

    def test_seed_far_away_rejects(self):
        row, info = select_target_row(
            self.result['clusters'], self.k, seed_uv=(2.0, 2.0),
            max_seed_distance_px=5.0)
        self.assertIsNone(row)
        self.assertIsNone(info['selected_index'])
        self.assertIn('not_inside_or_near', info['reason'])

    def test_roi_selects_target(self):
        u, v = self.top_uv
        row, info = select_target_row(
            self.result['clusters'], self.k,
            roi_uv=(u - 30, v - 30, u + 30, v + 30))
        self.assertIsNotNone(row)
        self.assertEqual(row['index'], self.result['selected']['index'])
        self.assertEqual(info['mode'], 'roi')
        self.assertGreater(info['roi_overlap'], 0.05)

    def test_seed_or_roi_required(self):
        with self.assertRaises(ValueError):
            select_target_row(self.result['clusters'], self.k)


class PCDTests(unittest.TestCase):
    def test_binary_pcd_with_padding(self):
        pts = np.array([[0.1, 0.2, 0.3], [0.4, 0.5, 0.6]], dtype=np.float32)
        header = (
            '# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\n'
            'TYPE F F F\nCOUNT 1 1 1\nWIDTH 2\nHEIGHT 1\n'
            'VIEWPOINT 0 0 0 1 0 0 0\nPOINTS 2\nDATA binary\n'
        ).encode('ascii')
        payload = b''.join(np.hstack([p, np.float32(0)]).tobytes() for p in pts)
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / 'test.pcd'
            path.write_bytes(header + payload)
            loaded, meta = read_pcd_xyz(path, depth_min=0.05, depth_max=1.0)
        np.testing.assert_allclose(loaded, pts, atol=1e-6)
        self.assertEqual(meta['points_in_file'], 2)


if __name__ == '__main__':
    unittest.main(verbosity=2)
