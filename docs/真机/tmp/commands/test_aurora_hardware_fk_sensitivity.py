#!/usr/bin/env python3
"""Math/regression checks for hardware-reply FK sensitivity; no robot I/O."""
import copy
import unittest
import numpy as np
from audit_aurora_hardware_fk_sensitivity import (
    angles,fk,rz,ry,rx,rotation_angle,regression,audit)


class SensitivityTests(unittest.TestCase):
    def test_invalid_pulses(self):
        for p in ([500]*4,[500]*6,[500,600,825,float('nan'),500],[-1,600,825,110,500]):
            with self.assertRaises(ValueError):fk(p)
    def test_pulse_angles_and_signs(self):
        np.testing.assert_allclose(np.degrees(angles([500,600,825,110,500])),[0,-114,78,3.6,0],atol=1e-12)
        base=np.array([500,600,825,110,500])
        for i,sign in enumerate((1,-1,1,-1,1)):
            changed=base.copy();changed[i]+=1
            expected=np.zeros(5);expected[i]=sign*.24
            np.testing.assert_allclose(np.degrees(angles(changed)-angles(base)),expected,atol=1e-12)
    def test_so3_and_zero(self):
        for R in (rz(.7),ry(-1.3),rx(.2),fk([499,595,828,111,500])[:3,:3]):
            np.testing.assert_allclose(R.T@R,np.eye(3),atol=1e-14)
            self.assertAlmostEqual(np.linalg.det(R),1.)
        self.assertAlmostEqual(rotation_angle(np.eye(3)),0.)
    def test_wrist_only_rotates_endpoint_not_xyz(self):
        home=[500,600,825,110,500];changed=home.copy();changed[-1]=600
        np.testing.assert_allclose(fk(home)[:3,3],fk(changed)[:3,3],atol=1e-14)
        self.assertAlmostEqual(rotation_angle(fk(home)[:3,:3].T@fk(changed)[:3,:3]),24.)
    def test_small_joint_angles_accumulate_with_signed_pitch(self):
        home=fk([500,600,825,110,500])
        changed=fk([500,595,828,111,500])
        self.assertAlmostEqual(rotation_angle(changed[:3,:3]@home[:3,:3].T),1.68)
    def test_archive_model_match(self):
        r=regression();self.assertTrue(r['passed'])
        self.assertGreaterEqual(r['unique_pulse_vectors'],18)
        self.assertLess(r['max_xyz_residual_m'],1e-12)
    def test_evidence_scope_and_outputs(self):
        report=audit();rows=report['cross_window_hypothetical_scenarios']
        self.assertEqual(len(rows),4)
        self.assertFalse(report['offsets_applied'])
        self.assertFalse(report['robot_contacted'])
        self.assertFalse(report['same_time_hardware_vector_available'])
        self.assertFalse(report['hardware_reply_equals_sdk_input_verified'])
        self.assertGreater(report['historical_normal_tilt_lower_bound_under_assumed_deltas_deg'],11)
        for r in rows:
            self.assertGreater(r['hypothetical_historical_normal_tilt_median_deg'],12)
            self.assertLessEqual(r['camera_rotation_change_deg'],report['serial_chain_rotation_triangle_bound_deg'])
            self.assertGreater(r['endpoint_delta_norm_mm'],3)
            self.assertTrue(r['not_historical_correction_or_current_pose'])
    def test_no_input_mutation(self):
        p=[499,595,828,111,500];saved=copy.deepcopy(p);fk(p);self.assertEqual(p,saved)


if __name__=='__main__':unittest.main(verbosity=2)
