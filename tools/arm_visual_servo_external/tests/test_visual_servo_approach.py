#!/usr/bin/env python3
"""Pure planning tests for visual_servo_approach.py (no camera/ROS/motion)."""
import importlib.util
import unittest
from pathlib import Path

SCRIPT = Path(__file__).resolve().parents[1] / 'src/human_direct/visual_servo_approach.py'
spec = importlib.util.spec_from_file_location('visual_servo_approach', SCRIPT)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class ApproachPlanTests(unittest.TestCase):
    def test_center_x_uses_id6_with_min_step(self):
        row = module.plan_cycle(-120, 0, 164, tol_px=12)
        self.assertEqual(row['action'], 'center')
        self.assertEqual(row['deltas'], {6: 30})   # capped at max_step6

    def test_center_y_uses_id3_with_min_step(self):
        row = module.plan_cycle(0, 20, 164, tol_px=12)
        self.assertEqual(row['action'], 'center')
        self.assertEqual(row['deltas'], {3: -10})  # min_step applied

    def test_centered_approaches_with_negative_id5(self):
        row = module.plan_cycle(5, -5, 164, tol_px=12, approach_step=20)
        self.assertEqual(row['action'], 'approach')
        self.assertEqual(row['deltas'], {5: -20})

    def test_depth_target_stops(self):
        row = module.plan_cycle(0, 0, 95, target_depth_mm=100)
        self.assertEqual(row['action'], 'depth_target_reached')
        self.assertEqual(row['deltas'], {})

    def test_budget_stops(self):
        row = module.plan_cycle(0, 0, 164, remaining={5: 0})
        self.assertEqual(row['action'], 'budget_stop')
        self.assertEqual(row['deltas'], {})

    def test_never_commands_gripper_axes(self):
        for dx, dy in ((0, 0), (-120, 80), (200, -200)):
            row = module.plan_cycle(dx, dy, 164)
            self.assertNotIn(1, row['deltas'])
            self.assertNotIn(2, row['deltas'])

    def test_no_module_side_effects(self):
        text = SCRIPT.read_text()
        self.assertNotIn('if __name__', text.split('def main(')[0])
        self.assertNotIn('create_publisher', text)


if __name__ == '__main__':
    unittest.main(verbosity=2)
