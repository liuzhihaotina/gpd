#!/usr/bin/env python3
"""Offline support-plane consistency tests; no ROS/network or motion."""
import unittest
import numpy as np
from aurora_chain_geometry import support_chain_diagnostic


class ChainTests(unittest.TestCase):
    def test_horizontal_plane_translation_and_normal_sign(self):
        T=np.eye(4);T[:3,3]=[.1,.2,.3]
        for normal,d in [([0,0,1],-.2),([0,0,-2],.4)]:
            r=support_chain_diagnostic([{'index':0,'frame_accepted':True,
                'table_normal':normal,'table_plane_d':d}],T)
            self.assertTrue(r['support_consistent_with_base_horizontal'])
            self.assertEqual(r['median_tilt_from_base_vertical_deg'],0)
            row=r['observations'][0]
            # camera plane z=.2 maps to base plane z=.5.
            p=np.array([.1,.2,.5])
            self.assertAlmostEqual(np.dot(row['normal_base'],p)+row['support_plane_base_d_m'],0)
            self.assertFalse(r['absolute_3d_geometry_validated'])
            self.assertFalse(r['execution_allowed'])

    def test_known_rotation_inconsistency_not_automatically_fixed(self):
        a=np.deg2rad(14)
        T=np.eye(4);T[:3,:3]=[[np.cos(a),0,np.sin(a)],[0,1,0],[-np.sin(a),0,np.cos(a)]]
        snapshot=T.copy()
        r=support_chain_diagnostic([{'frame_accepted':True,'table_normal':[0,0,1]}],T)
        self.assertAlmostEqual(r['median_tilt_from_base_vertical_deg'],14)
        self.assertFalse(r['support_consistent_with_base_horizontal'])
        self.assertFalse(r['calibration_cause_identified'])
        np.testing.assert_array_equal(T,snapshot)

    def test_missing_and_rejected_frames_do_not_claim_consistency(self):
        r=support_chain_diagnostic([{'frame_accepted':False,'table_normal':[0,0,1]}],np.eye(4))
        self.assertIsNone(r['median_tilt_from_base_vertical_deg'])
        self.assertIsNone(r['support_consistent_with_base_horizontal'])

    def test_improper_transform_and_zero_normal_rejected(self):
        T=np.eye(4);T[0,0]=-1
        with self.assertRaises(ValueError):support_chain_diagnostic([],T)
        with self.assertRaises(ValueError):support_chain_diagnostic([
            {'frame_accepted':True,'table_normal':[0,0,0]}],np.eye(4))
        with self.assertRaises(ValueError):support_chain_diagnostic([],np.eye(4),diagnostic_limit_deg=float('nan'))


if __name__=='__main__':
    unittest.main()
