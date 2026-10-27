#!/usr/bin/env python3
"""Pure decision tests for visual_servo_rgb.py (no camera/ROS/motion)."""
import importlib.util
import unittest
from pathlib import Path

SCRIPT = Path(__file__).resolve().parents[1] / 'src/human_direct/visual_servo_rgb.py'
spec = importlib.util.spec_from_file_location('visual_servo_rgb', SCRIPT)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def decide(**kw):
    base = dict(dx=0, dy=0, width=120, last_width=None, last_action=None,
                center_tol=35, y_tol=30, approach_step=10, gain_px=2, stalls=0)
    base.update(kw)
    return module.choose_action(**base)


class RgbServoDecisionTests(unittest.TestCase):
    def test_centers_x_with_id6(self):
        row = decide(dx=-100)
        self.assertEqual(row['action'], 'center_x')
        self.assertIn(6, row['deltas'])
        self.assertGreater(row['deltas'][6], 0)

    def test_centers_y_with_id3(self):
        row = decide(dy=60)
        self.assertEqual(row['action'], 'center_y')
        self.assertLess(row['deltas'][3], 0)

    def test_first_trial_uses_id5_minus(self):
        row = decide()
        self.assertEqual(row['action'], 'approach')
        self.assertEqual(row['axis'], 5)
        self.assertEqual(row['deltas'], {5: -10})

    def test_keeps_direction_when_width_grows(self):
        row = decide(width=130, last_width=120, last_action=(5, -1))
        self.assertEqual(row['axis'], 5)
        self.assertEqual(row['sign'], -1)
        self.assertEqual(row['note'], 'growing')

    def test_flips_direction_when_width_shrinks(self):
        row = decide(width=110, last_width=120, last_action=(5, -1))
        self.assertEqual(row['axis'], 5)
        self.assertEqual(row['sign'], 1)
        self.assertEqual(row['note'], 'flip_direction')

    def test_switches_axis_after_two_stalls(self):
        row = decide(width=120, last_width=120, last_action=(5, -1), stalls=1)
        self.assertEqual(row['axis'], 4)
        self.assertEqual(row['note'], 'switch_axis')

    def test_never_commands_gripper_or_rotation(self):
        for kw in ({}, {'dx': -100}, {'dy': 80}, {'width': 130, 'last_width': 120,
                                                   'last_action': (4, 1)}):
            row = decide(**kw)
            self.assertNotIn(1, row.get('deltas', {}))
            self.assertNotIn(2, row.get('deltas', {}))

    def test_no_module_side_effects(self):
        text = SCRIPT.read_text()
        self.assertNotIn('if __name__', text.split('def main(')[0])


if __name__ == '__main__':
    unittest.main(verbosity=2)
