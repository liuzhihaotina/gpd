#!/usr/bin/env python3
"""Offline tests for pure helpers in servo_delta_move.py.

Deliberately never calls main(): main() can SSH, publish ROS messages and move
the arm. Only parsing/planning helpers are exercised here.
"""
import ast
import importlib.util
import unittest
from pathlib import Path

SCRIPT = Path(__file__).resolve().parents[1] / 'src/human_direct/servo_delta_move.py'
spec = importlib.util.spec_from_file_location('human_direct_delta_helpers', SCRIPT)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class DeltaHelperTests(unittest.TestCase):
    def test_parse_delta_forms(self):
        for text, want in (('10', 10), ('+10', 10), ('-10', -10), (10, 10), (-10, -10)):
            with self.subTest(text=text):
                self.assertEqual(module.parse_delta(text), want)

    def test_parse_delta_rejects(self):
        for bad in ('0', '+0', '', '  ', 'x', '1.5', '--1', True, None):
            with self.subTest(bad=bad), self.assertRaises(module.Refused):
                module.parse_delta(bad)

    def test_parse_deltas_six_values_with_zero(self):
        self.assertEqual(module.parse_deltas('0,10,0,0,0,0'), [0, 10, 0, 0, 0, 0])
        self.assertEqual(module.parse_deltas('-5, +5, 0,0,0,0'), [-5, 5, 0, 0, 0, 0])

    def test_parse_deltas_rejects_wrong_count_or_junk(self):
        for bad in ('', '1,2,3', '1,2,3,4,5,6,7', '1,2,3,4,5,x', '1,2,3,4,5,1.5', None):
            with self.subTest(bad=bad), self.assertRaises(module.Refused):
                module.parse_deltas(bad)

    def test_plan_target_bounds_without_delta_cap(self):
        self.assertEqual(module.plan_target(300, 10), 310)
        self.assertEqual(module.plan_target(300, -250), 50)
        self.assertEqual(module.plan_target(300, 700), 1000)
        self.assertEqual(module.plan_target(300, 600), 900)

    def test_plan_target_refuses_out_of_bounds(self):
        cases = [(5, -10), (995, 10), (300, 0), (300, None), (True, 10), (300, 1001)]
        for current, delta in cases:
            with self.subTest(current=current, delta=delta), self.assertRaises(module.Refused):
                module.plan_target(current, delta)

    def test_plan_target_refuses_bad_bounds(self):
        for low, high in ((1000, 0), (0, 1001), (-1, 1000), (0, 0)):
            with self.subTest(low=low, high=high), self.assertRaises(module.Refused):
                module.plan_target(300, 10, min_pulse=low, max_pulse=high)

    def test_build_ros_message_single_axis(self):
        msg = module.build_ros_message(1, 310, 2.0)
        self.assertEqual(msg, {'duration': 2.0, 'position_unit': 'pulse',
                               'position': [{'id': 1, 'position': 310.0}]})

    def test_script_has_no_module_level_side_effects(self):
        tree = ast.parse(SCRIPT.read_text())
        calls = [n for n in tree.body if isinstance(n, ast.Expr) and isinstance(n.value, ast.Call)]
        self.assertEqual(calls, [], 'module level calls are unexpected')
        self.assertNotIn('if __name__', SCRIPT.read_text().split('def main(')[0])


if __name__ == '__main__':
    unittest.main(verbosity=2)
