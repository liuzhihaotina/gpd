#!/usr/bin/env python3
"""Pure-plan tests for visual_servo_plan.py (no camera, ROS, SSH or motion)."""
import importlib.util
import json
import unittest
from pathlib import Path

SCRIPT = Path(__file__).resolve().parents[1] / 'src/human_direct/visual_servo_plan.py'
spec = importlib.util.spec_from_file_location('visual_servo_plan', SCRIPT)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def frame(center, *, tips=True, status='DETECTED_PROXY_ONLY'):
    result = {'image_width_px': 640, 'image_height_px': 400,
              'detection': {'status': status, 'pixels': 100, 'center_xy_px': list(center)},
              'gripper_tip_candidates': {'status': 'HOLD', 'left': None, 'right': None,
                                         'candidate_components': []}}
    if tips:
        result['gripper_tip_candidates'] = {
            'status': 'TWO_TIP_CANDIDATES_CLIPPED',
            'left': {'center_xy_px': [260.0, 380.0]},
            'right': {'center_xy_px': [300.0, 380.0]},
            'candidate_components': []}
    return result


class PlanTests(unittest.TestCase):
    def test_tips_midpoint_reference_and_capped_steps(self):
        row = module.plan(frame((300, 220)), target='tips_mid', gain_x=0.2, gain_y=0.2, max_step=10)
        self.assertEqual(row['reference']['kind'], 'tips_mid')
        self.assertEqual(row['reference']['xy_px'], [280.0, 380.0])
        self.assertAlmostEqual(row['error_px']['dx'], 20.0)
        self.assertAlmostEqual(row['error_px']['dy'], -160.0)
        steps = {s['servo_id']: s['delta_pulse'] for s in row['suggestions']}
        self.assertEqual(steps, {6: 4, 5: -10})
        self.assertFalse(row['executable'])
        self.assertFalse(row['motion_sent'])
        self.assertTrue(row['dry_run'])

    def test_ambiguous_tips_fall_back_to_image_center(self):
        row = module.plan(frame((300, 220), tips=False), target='tips_mid')
        self.assertEqual(row['reference']['kind'], 'image_center')
        self.assertTrue(any('fell back' in c for c in row['caveats']))
        self.assertEqual(row['tips']['status'], 'HOLD')

    def test_deadband_suppresses_steps(self):
        row = module.plan(frame((280, 380)), target='tips_mid', deadband=4)
        self.assertEqual(row['suggestions'], [])
        self.assertEqual(row['reason'], 'within_deadband_or_zero_step')
        self.assertTrue(row['executable'] is False)

    def test_undetected_block_has_no_suggestion(self):
        row = module.plan(frame((0, 0), status='HOLD'))
        self.assertEqual(row['suggestions'], [])
        self.assertEqual(row['reason'], 'red_block_not_detected')

    def test_signs_flip_direction(self):
        row = module.plan(frame((300, 220)), target='tips_mid', sign_x=-1, sign_y=-1, max_step=50)
        steps = {s['servo_id']: s['delta_pulse'] for s in row['suggestions']}
        self.assertEqual(steps, {6: -4, 5: 32})

    def test_default_target_is_image_center(self):
        row = module.plan(frame((300, 220)))
        self.assertEqual(row['reference']['kind'], 'image_center')

    def test_explicit_point_target(self):
        row = module.plan(frame((300, 220), tips=False), target='point', point=[300, 220])
        self.assertEqual(row['reference']['kind'], 'explicit_point')
        self.assertTrue(row['executable'] is False)

    def test_script_never_publishes_or_runs_main_on_import(self):
        text = SCRIPT.read_text()
        self.assertNotIn('create_publisher', text)
        self.assertNotIn('ServosPosition', text)
        self.assertNotIn('publish(', text)
        self.assertNotIn('if __name__', text.split('def main(')[0])


if __name__ == '__main__':
    unittest.main(verbosity=2)
