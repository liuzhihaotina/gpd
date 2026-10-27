#!/usr/bin/env python3
"""Pure guard tests for visual_servo_loop.py (no camera, ROS, SSH or motion)."""
import importlib.util
import unittest
from pathlib import Path

SCRIPT = Path(__file__).resolve().parents[1] / 'src/human_direct/visual_servo_loop.py'
spec = importlib.util.spec_from_file_location('visual_servo_loop', SCRIPT)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def plan(*pairs):
    return {'suggestions': [{'servo_id': axis, 'delta_pulse': delta}
                            for axis, delta in pairs]}


class BudgetTests(unittest.TestCase):
    def test_caps_each_step(self):
        deltas, why = module.budget_step(plan((6, 9), (5, -20)),
                                         max_step=3,
                                         remaining={6: 12, 5: 12})
        self.assertIsNone(why)
        self.assertEqual(deltas, {6: 3, 5: -3})

    def test_budget_caps_accumulated_motion(self):
        deltas, why = module.budget_step(plan((6, 3)), max_step=3,
                                         remaining={6: 2})
        self.assertIsNone(why)
        self.assertEqual(deltas, {6: 2})
        deltas, why = module.budget_step(plan((6, 3)), max_step=3,
                                         remaining={6: 0})
        self.assertIsNone(deltas)
        self.assertEqual(why, 'axis_6_budget_exhausted')

    def test_no_suggestions_is_refusal(self):
        deltas, why = module.budget_step(plan(), max_step=3,
                                         remaining={i: 5 for i in range(1, 7)})
        self.assertIsNone(deltas)
        self.assertEqual(why, 'no_step_after_caps')

    def test_module_does_not_publish_on_import(self):
        text = SCRIPT.read_text()
        self.assertNotIn('create_publisher', text)
        self.assertNotIn('if __name__', text.split('def main(')[0])


if __name__ == '__main__':
    unittest.main(verbosity=2)
