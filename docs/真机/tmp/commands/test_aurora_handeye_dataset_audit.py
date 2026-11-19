#!/usr/bin/env python3
"""Synthetic invariants that a fixed hand-eye cannot overcome. Offline only."""
import unittest
import numpy as np
from audit_aurora_handeye_dataset import relative_angle_gap,same_endpoint_camera_delta
from inspect_aurora_marker_excitation_readonly import pose_matrix,rotation_vector,excitation


def transform(rot,xyz):
    T=np.eye(4);T[:3,:3]=rotation_vector(rot);T[:3,3]=xyz
    return T


class HandeyeDatasetTests(unittest.TestCase):
    def test_fixed_handeye_equal_rotation_angles(self):
        X=transform([.2,-.3,.1],[.04,-.03,.08])
        Y=transform([.1,.2,.3],[.3,.05,.02])
        E1=transform([0,.2,0],[.1,0,.1])
        E2=transform([.15,.5,.2],[.12,.03,.15])
        C1=np.linalg.inv(X)@np.linalg.inv(E1)@Y
        C2=np.linalg.inv(X)@np.linalg.inv(E2)@Y
        a,b,gap=relative_angle_gap(E1,E2,C1,C2)
        self.assertAlmostEqual(a,b,places=10)
        self.assertLess(gap,1e-10)

    def test_same_endpoint_translation_difference_cannot_be_removed(self):
        E=transform([.1,.3,.2],[.2,-.1,.1])
        X=transform([.2,-.5,.3],[-.1,.02,.03])
        C1=transform([2.1,-1.8,.4],[.03,.02,.23])
        C2=C1.copy();C2[:3,3]+=[.0046,.0005,-.0004]
        before=same_endpoint_camera_delta(C1,C2)
        after=same_endpoint_camera_delta(E@X@C1,E@X@C2)
        self.assertAlmostEqual(before['translation_norm_m'],after['translation_norm_m'],places=12)
        self.assertGreater(after['translation_norm_m'],.0046)

    def test_same_robot_endpoint_different_camera_rotation_fails_conjugacy(self):
        E=np.eye(4);C1=np.eye(4);C2=transform([0,0,.02],[0,0,0])
        a,b,gap=relative_angle_gap(E,E,C1,C2)
        self.assertEqual(a,0)
        self.assertAlmostEqual(gap,np.degrees(.02),places=10)

    def test_static_frame_duplication_does_not_add_motion_directions(self):
        E=transform([0,0,.1],[.1,0,0])
        result=excitation([E,E.copy(),E.copy()])
        self.assertEqual(result['translation_linear_system_rank'],0)
        self.assertFalse(result['dataset_ready_for_calibration'])


if __name__=='__main__':
    unittest.main()
