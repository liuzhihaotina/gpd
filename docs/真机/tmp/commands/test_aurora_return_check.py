#!/usr/bin/env python3
"""Offline tests for non-executable plan and image-result classifications."""
import unittest
from analyze_aurora_return_images import assess
from prepare_aurora_return_check import build_plan,HOME


def report(shift=None):
    return {'schema':'aurora-return-tiled-flow-v1','measurement_available':shift is not None,
            'accepted_tile_shift_median_px':shift}


class ReturnCheckTests(unittest.TestCase):
    def test_plan_exact_continuity_only_id6_no_execution(self):
        p=build_plan();state=HOME.copy();counts={'increasing':0,'decreasing':0}
        self.assertFalse(p['execution_allowed'])
        self.assertFalse(p['robot_connection_attempted'])
        for s in p['steps']:
            self.assertEqual(s['expected_start_id6_to_id1'],state)
            target=s['proposed_target_id6_to_id1']
            self.assertEqual(target[1:],HOME[1:])
            self.assertIn(target[0],(495,500,505))
            self.assertFalse(s['motion_authorized'])
            self.assertFalse(s['fresh_fk_path_checked'])
            if s['capture_after']:
                self.assertEqual(target,HOME)
                counts[s['direction_id6']]+=1
            state=target
        self.assertEqual(counts,{'increasing':3,'decreasing':3})
        self.assertEqual(state,HOME)

    def test_low_shift_is_not_metric_or_motion_validation(self):
        r=assess([report(.02)]*9,[report(.08)]*3)
        self.assertEqual(r['status'],'no_large_image_shift_detected')
        self.assertFalse(r['pixel_limits_are_metric_accuracy'])
        self.assertFalse(r['execution_allowed'])

    def test_bad_texture_not_pass(self):
        r=assess([report(.01)]*8+[report()],[report(.02)]*3)
        self.assertEqual(r['status'],'measurement_unavailable')

    def test_static_drift_and_return_anomaly_distinguished(self):
        self.assertEqual(assess([report(.12)]*9,[report(.15)]*3)['status'],
                         'static_baseline_unstable')
        self.assertEqual(assess([report(.02)]*9,[report(8.4)]*3)['status'],
                         'return_inconsistency_detected')

    def test_insufficient_arrivals_and_bad_limits(self):
        self.assertEqual(assess([report(.01)]*9,[report(.03)])['status'],'measurement_unavailable')
        self.assertEqual(assess([report(.01)]*9,[report(2.)])['status'],
                         'return_inconsistency_detected')
        with self.assertRaises(ValueError):assess([],[],stable_limit_px=.2,return_limit_px=.1)
        with self.assertRaises(ValueError):assess([report(float('nan'))]*9,[report(.03)]*3)
        with self.assertRaises(ValueError):assess([],[],stable_limit_px=float('nan'))


if __name__=='__main__':
    unittest.main()
