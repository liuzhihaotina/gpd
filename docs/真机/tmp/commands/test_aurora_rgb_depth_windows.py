#!/usr/bin/env python3
"""Offline tests: paper registration is not a metric rigid motion estimate."""
import unittest
import numpy as np
from audit_aurora_rgb_depth_windows import transform_pixels,mask_alignment,plane_at_pixel


class CrossWindowTests(unittest.TestCase):
    def test_known_mask_translation_removed_by_independent_homography(self):
        a=np.zeros((80,100),bool);a[20:40,25:55]=True
        b=np.zeros_like(a);b[21:41,27:57]=True
        H=np.array([[1.,0,2],[0,1,1],[0,0,1]])
        r=mask_alignment(a,b,H)
        self.assertAlmostEqual(r['raw_centroid_shift_norm_px'],np.sqrt(5))
        self.assertAlmostEqual(r['residual_norm_px'],0)
        self.assertAlmostEqual(r['paper_warped_mask_iou'],1)
        self.assertFalse(r['silhouette_is_grasp_or_top_center'])

    def test_block_only_shift_remains_after_paper_identity(self):
        a=np.zeros((80,100),bool);a[20:40,25:55]=True
        b=np.zeros_like(a);b[20:40,30:60]=True
        r=mask_alignment(a,b,np.eye(3))
        self.assertAlmostEqual(r['residual_norm_px'],5)
        self.assertFalse(r['height_parallax_or_segmentation_change_excluded'])

    def test_homography_forward_inverse_round_trip(self):
        H=np.array([[1.01,.001,-1.2],[-.001,1.002,.4],[.000001,.000002,1]])
        p=np.array([[100,120],[300,150],[500,320]],float)
        q=transform_pixels(p,H)
        np.testing.assert_allclose(transform_pixels(q,np.linalg.inv(H)),p,atol=1e-10)

    def test_plane_sign_and_scale_do_not_change_intersection(self):
        K=np.array([[400.,0,320],[0,400.,200],[0,0,1]])
        for n,d in [([0,0,1],-.2),([0,0,-1],.2),([0,0,2],-.4)]:
            self.assertAlmostEqual(plane_at_pixel(n,d,K,[360,260]),.2)

    def test_plane_is_blind_to_inplane_translation(self):
        # Translating a horizontal plane by 10mm along X leaves its normal/d
        # unchanged. Equal fitted depth cannot rule out scene/camera motion.
        n=np.array([0.,0.,1]);d=-.2;t=np.array([.01,0,0])
        self.assertEqual(d-float(n@t),d)

    def test_missing_masks_or_degenerate_projection_rejected(self):
        with self.assertRaises(ValueError):mask_alignment(np.zeros((20,20)),np.ones((20,20)),np.eye(3))
        with self.assertRaises(ValueError):transform_pixels([[0,0]],np.zeros((3,3)))
        K=np.eye(3)
        with self.assertRaises(ValueError):plane_at_pixel([1,0,0],-.1,K,[0,0])


if __name__=='__main__':unittest.main()
