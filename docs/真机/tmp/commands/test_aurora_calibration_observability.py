#!/usr/bin/env python3
"""Local synthetic design regression. No physical pose approval."""
import math
import unittest
import numpy as np
from design_aurora_calibration_observability import (
    angles,fk,fk_angles,rot_exp,rot_log,design,design_pulses,observability)


class DesignTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.report=design();cls.rows={d['label']:d for d in cls.report['designs']}
    def test_exp_log_roundtrip(self):
        for v in ([0,0,0],[1e-9,-2e-9,3e-9],[.1,-.2,.3],[1.,.2,-.5]):
            np.testing.assert_allclose(rot_log(rot_exp(v)),v,atol=1e-12)
    def test_angle_fk_matches_pulse_fk(self):
        for p in ([500,600,825,110,500],[460,560,800,90,500],[540,640,850,130,500]):
            np.testing.assert_allclose(fk_angles(angles(p)),fk(p),atol=1e-14)
    def test_single_axis_degenerate_even_nine_poses(self):
        self.assertEqual(self.rows['single_pitch_axis_9']['handeye_and_unknown_fixed_board']['rank_relative_1e7'],10)
    def test_moderate_excitation_condition_improves(self):
        old=self.rows['old_three_nominal']['handeye_and_unknown_fixed_board']['condition_number_if_full_rank']
        wider=self.rows['four_upstream_fractional_12']['handeye_and_unknown_fixed_board']['condition_number_if_full_rank']
        self.assertLess(wider,old)
    def test_terminal_motion_needed_for_internal_zero_observability(self):
        self.assertEqual(self.rows['three_upstream_joints_27']['plus_zero_q2_q3_only']['rank_relative_1e7'],13)
        self.assertEqual(self.rows['four_upstream_fractional_12']['plus_zero_q2_q3_only']['rank_relative_1e7'],14)
    def test_base_and_terminal_gauges_remain(self):
        rich=self.rows['four_upstream_fractional_12']['plus_zero_q1_q2_q3_q4']
        self.assertEqual(rich['rank_relative_1e7'],14);self.assertEqual(rich['nullity'],2)
        gauges=self.report['constructive_gauge_check']
        self.assertTrue(gauges['q1_zero_can_be_absorbed_by_unknown_board_pose'])
        self.assertTrue(gauges['q4_zero_can_be_absorbed_by_handeye_with_fixed_id2'])
    def test_static_duplicates_do_not_increase_rank(self):
        poses=design_pulses([0],[-20,0,20]);X=np.eye(4);X[:3,3]=[.04,.03,-.02];Y=np.eye(4);Y[:3,3]=[.2,.1,.03]
        first=observability(poses,X,Y);repeated=observability(poses*5,X,Y)
        self.assertEqual(first['rank_relative_1e7'],repeated['rank_relative_1e7'])
    def test_holdout_distinct_and_no_action_permission(self):
        train={tuple(p) for p in self.rows['four_upstream_fractional_12']['hypothetical_pulses_id6_to_id2']}
        held={tuple(p) for p in self.report['hypothetical_blind_distinct_poses']}
        self.assertFalse(train&held);self.assertEqual(len(held),4)
        self.assertFalse(self.report['execution_allowed'])
        self.assertIsNone(self.report['selected_executable_pose_sequence'])
        self.assertFalse(self.report['safety_or_visibility_verified'])
        self.assertFalse(self.report['robot_contacted'])


if __name__=='__main__':unittest.main(verbosity=2)
