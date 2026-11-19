#!/usr/bin/env python3
"""Offline tests for D435i reference camera chain. No ROS/SSH/motion."""
import json, tempfile, unittest
from pathlib import Path
from unittest.mock import patch
import numpy as np
import d435i_reference_camera_chain as c

class ReferenceChainTests(unittest.TestCase):
    def bundle(self, actual=(620,503,779,126,880)):
        ref=list(actual[:4])+[500]
        pose=[0,0,0,1,0,0,0]
        return {'schema':'d435i-reference-fk-bundle-v1','servo_command_sent':False,'execution_allowed':False,
                'actual_fk':{'input_pulses_id6_to_id2':list(actual),'solution':True,'pose_xyz_wxyz':pose},
                'reference_fk':{'input_pulses_id6_to_id2':ref,'solution':True,'pose_xyz_wxyz':pose}}
    def test_reference_pulses_only_replace_id2(self):
        self.assertEqual(c.reference_pulses([1,2,3,4,880]),[1,2,3,4,500])
    def test_camera_chain_uses_reference_pose(self):
        observation={'geometry_frame':c.FRAME,'captured_pulses_id6_to_id2':[620,503,779,126,880],
                     'center_camera_m':[0,0,1], 'edge_vectors_camera':[[1,0,0],[0,1,0]]}
        hand=np.eye(4)
        out=c.transform_observation(observation,self.bundle(),hand)
        self.assertEqual(out['camera_reference_pulses_id6_to_id2'][-1],500)
        self.assertFalse(out['actual_tool_fk_used_for_camera'])
    def test_actual_fk_mismatch_rejected(self):
        b=self.bundle();b['actual_fk']['input_pulses_id6_to_id2'][-1]=500
        with self.assertRaises(ValueError):c.transform_observation({'geometry_frame':c.FRAME,'captured_pulses_id6_to_id2':[620,503,779,126,880],'center_camera_m':[0,0,1]},b,np.eye(4))
    def test_bad_geometry_rejected(self):
        with self.assertRaises(ValueError):c.transform_observation({'geometry_frame':'wrong','captured_pulses_id6_to_id2':[620,503,779,126,880],'center_camera_m':[0,0,1]},self.bundle(),np.eye(4))
    def test_actual_wrist_cannot_rotate_camera(self):
        center={'geometry_frame':c.FRAME,'center_camera_m':[.02,.03,.2]}
        outputs=[]
        for wrist in [385,500,570,880]:
            actual=[620,503,779,126,wrist]
            bundle=self.bundle(actual)
            # Deliberately different actual tool orientation. Camera must ignore it.
            angle=np.deg2rad((wrist-500)*.24)
            bundle['actual_fk']['pose_xyz_wxyz']=[0,0,0,float(np.cos(angle/2)),float(np.sin(angle/2)),0,0]
            output=c.transform_observation({**center,'captured_pulses_id6_to_id2':actual},bundle,np.eye(4))
            outputs.append(output['center_base_m_candidate'])
            self.assertFalse(output['execution_allowed'])
        np.testing.assert_allclose(outputs,np.tile([.02,.03,.2],(4,1)),atol=1e-12)
    def test_actual_fk_as_reference_rejected(self):
        b=self.bundle()
        b['reference_fk']=b['actual_fk']
        with self.assertRaises(ValueError):
            c.camera_transform([620,503,779,126,880],b['reference_fk'],np.eye(4))
    def test_upstream_mismatch_rejected(self):
        b=self.bundle();b['reference_fk']['input_pulses_id6_to_id2'][0]+=1
        with self.assertRaises(ValueError):
            c.camera_transform([620,503,779,126,880],b['reference_fk'],np.eye(4))
    def test_rotation_and_point_direction_distinction(self):
        b=self.bundle();b['reference_fk']['pose_xyz_wxyz']=[.1,.2,.3,1,0,0,0]
        obs={'geometry_frame':c.FRAME,'captured_pulses_id6_to_id2':[620,503,779,126,880],
             'center_camera_m':[0,0,1],'edge_vectors_camera':[[1,0,0]]}
        out=c.transform_observation(obs,b,np.eye(4))
        np.testing.assert_allclose(out['center_base_m_candidate'],[.1,.2,1.3])
        np.testing.assert_allclose(out['edge_vectors_base_candidate'],[[1,0,0]])
    def test_nonfinite_or_nonrigid_rejected(self):
        with self.assertRaises(ValueError):c.pose_matrix([0,0,0,float('nan'),0,0,0])
        with self.assertRaises(ValueError):c.rigid(np.diag([-1,1,1,1]))
        with self.assertRaises(ValueError):c.pulses([500,500,500,500,1001])
    def test_no_servo_symbols(self):
        source=Path('/ws/docs/真机/tmp/commands/d435i_reference_camera_chain.py').read_text()
        self.assertNotIn('/servo_controller',source)
        self.assertNotIn('ServosPosition',source)

if __name__=='__main__':unittest.main()
