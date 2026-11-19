#!/usr/bin/env python3
"""Frame-boundary regression; local files/math only."""
import unittest
import numpy as np
from audit_table_grid_bridge import (
    audit,rigid,base_to_display,display_to_base,grid_xy_to_empirical_model_target)


class BridgeTests(unittest.TestCase):
    def test_rigid_roundtrip(self):
        a=.25;R=np.array([[np.cos(a),0,np.sin(a)],[0,1,0],[-np.sin(a),0,np.cos(a)]])
        o=np.array([.04,.02,.01]);p=np.array([.2,-.1,.03])
        np.testing.assert_allclose(display_to_base(base_to_display(p,R,o),R,o),p,atol=1e-14)
    def test_reject_nonrigid(self):
        with self.assertRaises(ValueError):rigid(np.eye(3)*2,[0,0,0])
    def test_interface_keeps_height_and_execution_unset(self):
        r=grid_xy_to_empirical_model_target([140,40],55.2)
        self.assertIsNone(r['height_target_m']);self.assertIsNone(r['joint_pulse_targets'])
        self.assertFalse(r['execution_allowed']);self.assertFalse(r['object_direction_aligned'])
        np.testing.assert_allclose(r['model_center_base_xy_m'],[.18542548833,.07617133410])
    def test_reject_unknown_dimensions_or_wrist(self):
        for p,pitch,id2 in [([140,40,28],55.2,500),([140,float('nan')],55.2,500),([140,40],66.,500),([140,40],55.2,655)]:
            with self.assertRaises(ValueError):grid_xy_to_empirical_model_target(p,pitch,id2_reference=id2)
    def test_current_anchor_not_independent_and_no_cancelled_correction(self):
        r=audit();self.assertFalse(r['current_display_anchor']['independent_validation'])
        self.assertLess(r['inverse_cancellation_check']['difference_norm_m'],1e-12)
        self.assertGreater(np.linalg.norm(r['not_interchangeable_base_xy_difference_mm']),40)
        self.assertFalse(r['gates']['execution_allowed'])
        self.assertFalse(r['robot_contacted'])
    def test_diagnostic_transfer_not_heldout_accuracy(self):
        r=audit()
        for row in r['historical_current_display_transfer_diagnostic']:
            self.assertTrue(row['not_valid_independent_accuracy_test_for_current_transform'])
        self.assertAlmostEqual(r['historical_independent_pointing']['measured_minus_intended_norm_mm'],2.5)
        self.assertGreater(r['historical_independent_pointing']['model_minus_measured_norm_mm'],3.)


if __name__=='__main__':unittest.main(verbosity=2)
