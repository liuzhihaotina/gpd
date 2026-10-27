"""Pure NumPy tests for analytic top-down candidates. No robot I/O."""
import math
import unittest

import numpy as np

from arm_visual_servo_external.planning.grasp_candidates import (
    generate_topdown_candidates,
)


def box_obb(*, long=0.040, short=0.020, height=0.030, yaw=0.0,
            center=(0.20, 0.02, 0.045), flags=None):
    c = np.asarray(center, dtype=float)
    y = math.radians(yaw)
    long_axis = np.asarray([math.cos(y), math.sin(y), 0.0])
    short_axis = np.asarray([-math.sin(y), math.cos(y), 0.0])
    return {
        'center_xyz': c.tolist(),
        'top_center_xyz': (c + np.asarray([0.0, 0.0, height / 2])).tolist(),
        'long_axis_xyz': long_axis.tolist(),
        'short_axis_xyz': short_axis.tolist(),
        'long_side_m': long,
        'short_side_m': short,
        'height_m': height,
        'quality_flags': flags or [],
        'frame': 'base',
    }


class CandidateTests(unittest.TestCase):
    def test_rectangle_two_yaws_and_pitches(self):
        result = generate_topdown_candidates(
            box_obb(), table_z_m=0.030,
            pitches_deg=(45.0, 50.0), pregrasp_clearance_m=0.060,
        )
        self.assertEqual(result['status'], 'OK')
        self.assertEqual(result['accepted_count'], 4)
        widths = sorted({round(row['width_m'], 6) for row in result['accepted']})
        self.assertEqual(widths, [0.020, 0.040])
        for row in result['accepted']:
            self.assertEqual(row['ik_status'], 'NOT_EVALUATED')
            self.assertEqual(row['approach_axis_xyz'], [0.0, 0.0, -1.0])
            self.assertAlmostEqual(row['pregrasp_center_xyz'][2], 0.120, places=6)

    def test_tool_endpoint_offset(self):
        tool = [0.010, 0.0, 0.020]
        result = generate_topdown_candidates(
            box_obb(center=(0.20, 0.0, 0.045)), table_z_m=0.030,
            pitches_deg=(50.0,), tool_tcp_endpoint_m=tool,
        )
        row = result['accepted'][0]
        self.assertTrue(row['tool_offset_applied'])
        self.assertEqual(row['tool_tcp_endpoint_m'] if 'tool_tcp_endpoint_m' in row else tool, tool)
        # radial yaw is 0; R=Ry(50): endpoint = center - R @ tool.
        p = math.radians(50.0)
        expected = np.asarray([0.20, 0.0, 0.045]) - np.asarray([
            math.cos(p) * 0.010 + math.sin(p) * 0.020,
            0.0,
            -math.sin(p) * 0.010 + math.cos(p) * 0.020,
        ])
        np.testing.assert_allclose(row['grasp_endpoint_xyz'], expected, atol=1e-9)
        self.assertAlmostEqual(row['tool_yaw_radial_deg'], 0.0, places=9)

    def test_multiple_pregrasp_clearances(self):
        result = generate_topdown_candidates(
            box_obb(long=0.030, short=0.030, center=(0.20, 0.0, 0.045)), table_z_m=0.030,
            pitches_deg=(50.0,), pregrasp_clearances_m=(0.060, 0.030),
        )
        self.assertEqual(result['accepted_count'], 2)
        self.assertEqual(result['config']['pregrasp_clearances_m'], [0.030, 0.060])
        by_clearance = {row['pregrasp_clearance_m']: row for row in result['accepted']}
        self.assertAlmostEqual(by_clearance[0.030]['pregrasp_center_xyz'][2], 0.090, places=9)
        self.assertAlmostEqual(by_clearance[0.060]['pregrasp_center_xyz'][2], 0.120, places=9)

    def test_square_collapses_to_one_yaw(self):
        result = generate_topdown_candidates(
            box_obb(long=0.030, short=0.030), table_z_m=0.030,
            pitches_deg=(45.0, 50.0),
        )
        self.assertEqual(result['accepted_count'], 2)
        self.assertEqual({row['grasp_axis'] for row in result['accepted']},
                         {'square_symmetric'})

    def test_opening_rejection(self):
        result = generate_topdown_candidates(
            box_obb(long=0.080, short=0.070), table_z_m=0.030,
            gripper_max_opening_m=0.062, pitches_deg=(50.0,),
        )
        self.assertEqual(result['status'], 'NO_CANDIDATES')
        self.assertTrue(all('opening_exceeds_gripper' in row['rejection_reasons']
                            for row in result['rejected']))

    def test_quality_flag_rejection(self):
        result = generate_topdown_candidates(
            box_obb(flags=['sparse_points_lt_300']), table_z_m=0.030,
            pitches_deg=(50.0,),
        )
        self.assertEqual(result['status'], 'NO_CANDIDATES')
        self.assertTrue(all('quality_flag:sparse_points_lt_300' in row['rejection_reasons']
                            for row in result['rejected']))

    def test_table_clearance_rejection(self):
        result = generate_topdown_candidates(
            box_obb(center=(0.20, 0.02, 0.032)), table_z_m=0.030,
            min_table_clearance_m=0.005, pitches_deg=(50.0,),
        )
        self.assertEqual(result['status'], 'NO_CANDIDATES')
        self.assertTrue(all('table_clearance_below_min' in row['rejection_reasons']
                            for row in result['rejected']))

    def test_workspace_rejection(self):
        result = generate_topdown_candidates(
            box_obb(center=(0.40, 0.02, 0.045)), table_z_m=0.030,
            workspace={'r_min': 0.05, 'r_max': 0.30, 'z_min': 0.03, 'z_max': 0.20},
            pitches_deg=(50.0,),
        )
        self.assertEqual(result['status'], 'NO_CANDIDATES')
        self.assertTrue(all('grasp_radial_outside_workspace' in row['rejection_reasons']
                            for row in result['rejected']))

    def test_pitch_band_is_enforced(self):
        with self.assertRaises(ValueError):
            generate_topdown_candidates(box_obb(), table_z_m=0.030,
                                        pitches_deg=(30.0, 60.0))


if __name__ == '__main__':
    unittest.main(verbosity=2)
