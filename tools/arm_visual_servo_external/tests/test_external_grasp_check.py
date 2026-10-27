"""Offline tests for external_grasp_check (no ROS, no camera)."""
import importlib.util
import unittest
from pathlib import Path

import numpy as np

SCRIPT = Path(__file__).resolve().parents[1] / 'src/human_direct/external_grasp_check.py'
spec = importlib.util.spec_from_file_location('external_grasp_check', SCRIPT)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def frame(red_shift=(0, 0), jaw_shift=(0, 0), with_right=True):
    image = np.full((240, 340, 3), 210, np.uint8)
    rx, ry = red_shift
    image[100 + ry:180 + ry, 120 + rx:200 + rx] = [210, 20, 20]
    jx, jy = jaw_shift
    image[90 + jy:210 + jy, 80 + jx:115 + jx] = 20
    if with_right:
        image[90 + jy:210 + jy, 205 + jx:240 + jx] = 20
    return image


class ExternalGraspCheckTests(unittest.TestCase):
    def test_both_jaws_inside_and_parallel(self):
        row = module.analyze_frame(frame())
        self.assertEqual(row['status'], 'BOTH_JAWS_VISIBLE')
        self.assertTrue(row['block_inside_opening'])
        self.assertLessEqual(abs(row['parallel_error_deg']), 2.0)
        self.assertTrue(all(-1.0 <= gap <= 6.0 for gap in row['gaps_px']))

    def test_one_jaw_infers_partner(self):
        row = module.analyze_frame(frame(with_right=False))
        self.assertEqual(row['status'], 'ONE_JAW_VISIBLE')
        self.assertIsNone(row['block_inside_opening'])
        partner = row['partner_inferred']
        self.assertEqual(partner['side'], 'right')
        self.assertTrue(partner['predicted_inside_image'])
        self.assertGreater(partner['predicted_centroid_xy'][0], row['red']['center_xy_px'][0])

    def test_compare_held_when_block_and_jaws_move_together(self):
        before = module.analyze_frame(frame())
        after = module.analyze_frame(frame(red_shift=(15, 8), jaw_shift=(15, 8)))
        comparison = module.compare_frames(before, after)
        self.assertEqual(comparison['status'], 'GRASP_CONFIRMED')
        self.assertTrue(comparison['grasp_confirmed'])
        self.assertFalse(comparison['slip_suspected'])

    def test_compare_slip_when_only_jaws_move(self):
        before = module.analyze_frame(frame())
        after = module.analyze_frame(frame(jaw_shift=(18, 0)))
        comparison = module.compare_frames(before, after)
        self.assertEqual(comparison['status'], 'SLIP_SUSPECTED')
        self.assertTrue(comparison['slip_suspected'])

    def test_missing_red_block(self):
        image = np.full((100, 100, 3), 200, np.uint8)
        row = module.analyze_frame(image)
        self.assertEqual(row['status'], 'NO_RED_BLOCK')
        self.assertIn('red_block_not_detected', row['reasons'])


if __name__ == '__main__':
    unittest.main()
