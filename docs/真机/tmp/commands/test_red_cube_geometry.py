#!/usr/bin/env python3
"""Offline geometry regression: no camera, ROS, SSH or servo commands."""
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
import numpy as np
from red_cube_geometry import axial_mean, diagnostic_axis, plane_basis, top_rectangle, transform_top_edges


class GeometryTests(unittest.TestCase):
    def fixture(self, angle=0.0, side=.028):
        # Fully sampled square tilted in 3D. PCA has no preferred edge here.
        normal = np.array([.2, .35, .915]); normal /= np.linalg.norm(normal)
        basis = plane_basis(normal)
        a = np.deg2rad(angle)
        rotation = np.array([[np.cos(a),-np.sin(a)],[np.sin(a),np.cos(a)]])
        u,v = np.meshgrid(np.linspace(-side/2,side/2,41),
                          np.linspace(-side/2,side/2,41))
        plane = np.column_stack((u.ravel(),v.ravel()))
        center = np.array([.04,-.03,.22])
        points = center + plane @ rotation.T @ basis.T
        return points, normal, center, basis @ rotation

    def test_rotated_square_edges_in_tilted_plane(self):
        for angle in (0,17,44,89,121):
            p,n,c,axes=self.fixture(angle)
            r=top_rectangle(p,n)
            self.assertTrue(r['geometry_checks_passed'])
            np.testing.assert_allclose(r['center_top_camera_m'],c,atol=1e-12)
            np.testing.assert_allclose(r['observed_sides_m'],[.028,.028],atol=1e-12)
            recovered=np.asarray(r['edge_vectors_camera'])
            np.testing.assert_allclose(np.max(abs(recovered@axes),axis=1),1,atol=1e-12)
            self.assertFalse(r['execution_allowed'])
            self.assertFalse(r['unseen_boundaries_verified'])

    def test_missing_half_not_invented_from_known_size(self):
        p,n,c,axes=self.fixture()
        partial=p[(p-c)@axes[:,0]>=0]
        r=top_rectangle(partial,n,expected_side_m=.028)
        self.assertFalse(r['geometry_checks_passed'])
        self.assertIn('observed_sides_disagree_with_reference_by_over_20pct',r['rejection_reasons'])
        self.assertLess(min(r['observed_sides_m']),.016)

    def test_triangle_rejects_rectangular_footprint(self):
        p,n,c,axes=self.fixture()
        uv=(p-c)@axes
        r=top_rectangle(p[uv[:,0]+uv[:,1]<=.000001],n)
        self.assertFalse(r['geometry_checks_passed'])
        self.assertIn('footprint_not_rectangular',r['rejection_reasons'])

    def test_top_edge_pair_swap_invariance_and_sparse_rejection(self):
        pair=np.array([[1.,0,0],[0,1.,0]])
        rows=[{'geometry_checks_passed':True,'edge_vectors_camera':
               (pair if i%2 else -pair[::-1]).tolist()} for i in range(6)]
        report=transform_top_edges(rows,np.eye(4))
        self.assertTrue(report['geometry_checks_passed'])
        self.assertFalse(report['execution_allowed'])
        self.assertEqual(sorted(report['edge_groups_base_xy_deg_mod180']),[0,90])
        sparse=transform_top_edges(rows[:2],np.eye(4))
        self.assertIn('too_few_supported_top_edge_frames',sparse['rejection_reasons'])

    def test_projection_preserves_3d_instead_of_forcing_orthogonal_xy(self):
        n=np.array([.6,.6,np.sqrt(.28)])
        a=np.pi/4
        rotation=np.array([[np.cos(a),-np.sin(a)],[np.sin(a),np.cos(a)]])
        edges=(plane_basis(n)@rotation).T
        rows=[{'geometry_checks_passed':True,'edge_vectors_camera':edges.tolist()}]*5
        report=transform_top_edges(rows,np.eye(4))
        self.assertIn('projected_edges_not_orthogonal_within_5deg_check_camera_chain',
                      report['rejection_reasons'])
        np.testing.assert_allclose(np.asarray(report['edge_vectors_base'])@
                                   np.asarray(report['edge_vectors_base']).T,np.eye(2),atol=1e-12)

    def test_sign_invariant_full_3d_axis(self):
        v=np.array([.2,.4,-.7]);v/=np.linalg.norm(v)
        axis=axial_mean([v,-v,v])
        np.testing.assert_allclose(abs(axis@v),1,atol=1e-12)
        out,source=diagnostic_axis({},[{'frame_accepted':True,'axis':v.tolist()},
                                      {'frame_accepted':False,'axis':[0,1,0]}])
        np.testing.assert_allclose(out,v)
        self.assertEqual(source,'accepted_samples.axis')
        self.assertGreater(abs(out[2]),.7)

    def test_image_angle_only_cannot_make_3d_axis(self):
        out,_=diagnostic_axis({'axis_camera_deg_xy_mod_180':31},[])
        self.assertIsNone(out)
        with self.assertRaises(ValueError):
            axial_mean([[1,0,0],[0,1,0]])
        with self.assertRaises(ValueError):
            top_rectangle(np.zeros((10,3)),[0,0,1])

    def test_converter_historical_3d_axes_position_unchanged(self):
        here=Path(__file__).resolve().parent
        report=here.parent/'data/aurora_repeat2_sample_20261020_142929.json'
        if not report.exists():
            self.skipTest('historical fixture absent')
        with tempfile.TemporaryDirectory() as tmp:
            output=Path(tmp)/'base.json'
            proc=subprocess.run([sys.executable,str(here/'perception_to_base.py'),
                '--report',str(report),'--camera-info',str(here.parents[1]/'received/camera_info.yaml'),
                '--endpoint-from-report','--plane-correction',str(here.parent/'data/perception_plane_correction_v1.json'),
                '--output',str(output)],capture_output=True,text=True)
            self.assertEqual(proc.returncode,0,proc.stderr)
            result=json.loads(output.read_text())
            old=json.loads((here.parent/'data/aurora_repeat2_base_20261020_142929.json').read_text())
            np.testing.assert_allclose(result['center_base_corrected_m'],old['center_base_corrected_m'],atol=1e-12)
            self.assertFalse(result['direction_diagnostic']['cube_edges_verified'])
            self.assertEqual(result['direction_diagnostic']['axis_source'],'accepted_samples.axis')
            self.assertFalse(np.isclose(result['object_yaw_base_deg'],old['object_yaw_base_deg']))


if __name__=='__main__':
    unittest.main()
