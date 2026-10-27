from dataclasses import replace
from pathlib import Path
import tempfile
import unittest
import numpy as np
from arm_visual_servo_external.vision.image_observation import detect_red, bind_reference, GraspReference
from arm_visual_servo_external.vision.grasp_reference_qualification import qualify_candidate
from arm_visual_servo_external.vision.readiness_supervisor import ReadinessSupervisor
from arm_visual_servo_external.protocol.bus_owner import Sample, Snapshot
from arm_visual_servo_external.tools.replay.replay_image import replay
from arm_visual_servo_external.vision.gripper_observation import detect_gripper, object_to_gripper_proxy_error
from arm_visual_servo_external.vision.local_image_response import fit_local_jacobian
from arm_visual_servo_external.vision.tracking_proposal import propose_tracking_step


class Fixtures:
    def setUp(self):
        self.rgb=np.zeros((100,120,3),np.uint8);self.rgb[30:60,40:70]=[200,0,0]
        self.state=Snapshot(tuple(Sample(i,500,99.8,99.9) for i in (6,5,4,3,2,1)),99.7,99.95)
        self.ref=GraspReference('test','a'*64,(50.,45.),(100,120),(500,)*6,2,True,
            {'qualified_for_reference_review':True,'motion_authorized':False})
    def live(self):return detect_red(self.rgb,frame_id='frame1',captured_monotonic=99.9,received_monotonic=99.95,source='live_monotonic')


class ImageTests(Fixtures, unittest.TestCase):
    def test_incomplete_candidate_is_rejected(self):
        r=qualify_candidate({'schema':'aurora-grasp-reference-candidate-v1'},evidence_root='/tmp')
        self.assertFalse(r['qualified_for_reference_review'])
        self.assertIn('missing_source_image',r['reasons'])
    def test_success_log_without_image_geometry_is_rejected(self):
        c={'schema':'aurora-grasp-reference-candidate-v1',
           'reference_id':'x','source_image':{},'capture':{},'measured_state':{},
           'gripper_geometry':{},'success_evidence':{},'scope':{}}
        r=qualify_candidate(c,evidence_root='/tmp')
        self.assertFalse(r['qualified_for_reference_review'])
        self.assertIn('not_verified_preclose_open_frame',r['reasons'])
    def test_reference_requires_qualification_audit(self):
        r=replace(self.ref,evidence_audit=None)
        self.assertIsNone(bind_reference(self.live(),r,self.state,clock=lambda:100.)[0])
    def test_tracking_proposal_uses_measured_state_and_reducing_jacobian(self):
        im=np.full((100,120,3),180,np.uint8); im[75:93,20:40]=20; im[75:93,80:100]=20; im[25:45,50:70]=[200,0,0]
        o=detect_red(im,frame_id='same',source='live_monotonic',captured_monotonic=99.97,received_monotonic=99.98);g=detect_gripper(im,frame_id='same',source='live_monotonic')
        paired=Snapshot(tuple(Sample(i,500,99.70+.04*n,99.71+.04*n)
                              for n,i in enumerate((6,5,4,3,2,1))),99.70,99.93)
        r=propose_tracking_step(o,g,paired,np.array([[1.,0.],[0.,1.]]),[6,5],now=100.,model_reference_id='r')
        self.assertEqual(r['status'],'TRACKING_PROXY_PROPOSAL_ONLY');self.assertFalse(r['execution_allowed']);self.assertTrue(r['requires_post_action_new_image'])
        self.assertFalse(r['metadata_provenance_authenticated']);self.assertFalse(r['local_jacobian_provenance_authenticated'])
        self.assertEqual(r['error_xy_px'],[0.0,-50.5])
    def test_offline_or_prestate_image_cannot_propose_tracking_even_with_supplied_state(self):
        im=np.full((100,120,3),180,np.uint8); im[75:93,20:40]=20; im[75:93,80:100]=20; im[25:45,50:70]=[200,0,0]
        offline=detect_red(im,frame_id='same')
        gripper=detect_gripper(im,frame_id='same')
        J=np.eye(2)
        row=propose_tracking_step(offline,gripper,self.state,J,[6,5],now=100.,model_reference_id='r')
        self.assertEqual(row['status'],'HOLD')
        self.assertIn('offline_frame_not_live',row['reasons'])
        live=detect_red(im,frame_id='same',source='live_monotonic',captured_monotonic=99.8,received_monotonic=99.95)
        live_gripper=detect_gripper(im,frame_id='same',source='live_monotonic')
        paired=Snapshot(tuple(Sample(i,500,99.70+.04*n,99.71+.04*n)
                              for n,i in enumerate((6,5,4,3,2,1))),99.70,99.93)
        row=propose_tracking_step(live,live_gripper,paired,J,[6,5],now=100.,model_reference_id='r')
        self.assertIn('image_not_new_and_paired_after_hardware_state',row['reasons'])
        row=propose_tracking_step(live,live_gripper,None,J,[6,5],now=100.,model_reference_id='r')
        self.assertIn('missing_six_axis_measured_snapshot',row['reasons'])

    def test_tracking_proposal_holds_without_jacobian_or_cached_state(self):
        im=np.full((100,120,3),180,np.uint8); im[75:93,20:40]=20; im[75:93,80:100]=20; im[25:45,50:70]=[200,0,0]
        o=detect_red(im,frame_id='same');g=detect_gripper(im,frame_id='same')
        r=propose_tracking_step(o,g,replace(self.state,samples=tuple(replace(s,source='target_cache') for s in self.state.samples)),np.eye(2),[6,5],now=100.,model_reference_id='r')
        self.assertEqual(r['status'],'HOLD');self.assertIn('snapshot_not_matching_hardware_measurement',r['reasons'])

    def test_component_center_and_bbox(self):
        f=self.live();self.assertEqual(f.center_xy_px,(54.5,44.5));self.assertEqual(f.component_pixels,900)
        self.assertEqual(f.bbox_xyxy_px,(40,30,70,60));self.assertTrue(f.object_visible)
    def test_gripper_proxy_requires_two_visible_components(self):
        im=np.full((100,120,3),180,np.uint8); im[75:93,20:40]=20; im[75:93,80:100]=20; im[25:45,50:70]=[200,0,0]
        gf=detect_gripper(im,frame_id='same')
        self.assertTrue(gf.complete_visible); self.assertEqual(gf.center_xy_px,(59.5,85.0))
        obj=detect_red(im,frame_id='same')

        self.assertEqual(object_to_gripper_proxy_error(obj,gf),(0.,-50.5))
    def test_gripper_proxy_rejects_partial_ambiguous_and_mismatched(self):
        im=np.full((100,120,3),180,np.uint8); im[75:95,0:20]=20; im[75:95,80:100]=20
        self.assertFalse(detect_gripper(im,frame_id='x').complete_visible)
        im=np.full((100,120,3),180,np.uint8); im[75:95,10:30]=20; im[75:95,50:70]=20; im[75:95,90:110]=20
        self.assertIn('ambiguous_gripper_candidates',detect_gripper(im,frame_id='x').reasons)
        gf=detect_gripper(np.pad(np.full((20,120,3),180,np.uint8),((60,20),(0,0),(0,0))),frame_id='a')
        with self.assertRaises(ValueError): object_to_gripper_proxy_error(self.live(),gf)
    def test_jacobian_fit_requires_real_post_action_provenance(self):
        rs=[]; J=np.array([[2.,.5],[-.25,1.5]])
        for i,d in enumerate(((1,0),(0,1),(-1,0),(0,-1))):
            before=np.array([20.,-10.]); after=before+J@np.array(d)
            rs.append({'reference_id':'r','source':'measured_hardware_action_and_new_image','error_before_px':before.tolist(),'error_after_px':after.tolist(),'measured_delta_id_to_pulse':list(d),'frame_before_id':f'b{i}','frame_after_id':f'a{i}','action_sent_stamp':1.+i,'frame_after_stamp':1.1+i})
        out=fit_local_jacobian(rs,ids=[6,5],reference_id='r',max_residual_px=.01)
        self.assertTrue(out['numeric_fit_valid']);self.assertFalse(out['qualified']);self.assertFalse(out['model_usable_for_live_control'])
        np.testing.assert_allclose(out['model']['jacobian_px_per_pulse'],J,atol=1e-10); self.assertFalse(out['motion_authorized'])
        rs[1]['source']='target_cache'; self.assertFalse(fit_local_jacobian(rs,ids=[6,5],reference_id='r')['qualified'])
    def test_jacobian_fit_rejects_rank_deficient_repeated_moves(self):
        rs=[{'reference_id':'r','source':'measured_hardware_action_and_new_image','error_before_px':[0,0],'error_after_px':[1,2],'measured_delta_id_to_pulse':[1,0],'frame_before_id':str(i),'frame_after_id':str(i+1),'action_sent_stamp':1.,'frame_after_stamp':2.} for i in range(3)]
        self.assertFalse(fit_local_jacobian(rs,ids=[6,5],reference_id='r')['qualified'])
    def test_replay_cannot_be_timestamped_live(self):
        with self.assertRaises(ValueError):detect_red(self.rgb,frame_id='x',captured_monotonic=100.)
    def test_blank_and_clipped_rejected(self):
        self.assertFalse(detect_red(np.zeros_like(self.rgb),frame_id='blank').object_visible)
        self.rgb[0:35,40:70]=[200,0,0]
        self.assertFalse(self.live().object_visible)
    def test_two_instances_rejected(self):
        self.rgb[65:95,80:110]=[200,0,0]
        self.assertTrue(self.live().ambiguous_components)
    def test_missing_reference_does_not_default_image_center(self):
        obs,reasons=bind_reference(self.live(),None,self.state,clock=lambda:100.)
        self.assertIsNone(obs);self.assertIn('missing_grasp_reference',reasons)
    def test_explicit_reference_error_and_pose_binding(self):
        obs,reasons=bind_reference(self.live(),self.ref,self.state,clock=lambda:100.)
        self.assertEqual(reasons,[]);self.assertEqual(obs.error_xy_px,(4.5,-.5))
        changed=replace(self.ref,measured_pulses_id6_to_id1=(600,)*6)
        self.assertIsNone(bind_reference(self.live(),changed,self.state,clock=lambda:100.)[0])
    def test_reference_rejects_cached_or_stale_measurement(self):
        for samples in (tuple(replace(s,source='target_cache') for s in self.state.samples),
                        tuple(replace(s,received_monotonic=98.) for s in self.state.samples)):
            obs,reasons=bind_reference(self.live(),self.ref,replace(self.state,samples=samples),clock=lambda:100.)
            self.assertIsNone(obs);self.assertIn('measured_pose_invalid_or_stale',reasons)
    def test_reference_evidence_invalid(self):
        for r in (replace(self.ref,contact_alignment_reviewed=False),replace(self.ref,target_xy_px=(999,0)),replace(self.ref,source_image_sha256='bad')):
            self.assertIsNone(bind_reference(self.live(),r,self.state,clock=lambda:100.)[0])
    def test_source_capture_age_not_receipt_age(self):
        f=replace(self.live(),captured_monotonic=98.,received_monotonic=100.)
        self.assertIsNone(bind_reference(f,self.ref,self.state,clock=lambda:100.)[0])
    def test_real_archived_image_is_readonly_hold(self):
        p=Path('/ws/docs/真机/tmp/data/visual_approach_observation_20261023_123202/rgb.png')
        with tempfile.TemporaryDirectory() as t:
            r=replay(p,Path(t)/'replay')
            self.assertTrue(r['features']['object_visible'])
            self.assertEqual(r['readiness']['status'],'HOLD')
            self.assertIsNone(r['features']['captured_monotonic'])
            self.assertFalse(r['servo_command_sent'])


class SupervisorTests(Fixtures, unittest.TestCase):
    def inputs(self):
        f=self.live();obs,_=bind_reference(f,self.ref,self.state,clock=lambda:100.)
        return f,obs
    def supervisor(self):return ReadinessSupervisor(clock=lambda:100.,boot_id='boot',reference_id='test')
    def check(self,s,*,state=None,f=None,obs=None,boot='boot'):
        ff,oo=self.inputs()
        return s.check(snapshot=self.state if state is None else state,
            features=ff if f is None else f,observation=oo if obs is None else obs,boot_id=boot)
    def test_all_inputs_only_allows_proposal(self):
        r=self.check(self.supervisor());self.assertTrue(r['can_propose'])
        self.assertFalse(r['execution_allowed']);self.assertFalse(r['grasp_ready'])
    def test_cached_source_rejected(self):
        samples=list(self.state.samples);samples[0]=replace(samples[0],source='target_cache')
        r=self.check(self.supervisor(),state=replace(self.state,samples=tuple(samples)))
        self.assertIn('not_hardware_measurement',r['reasons'])
    def test_missing_duplicate_or_stale_axes(self):
        bads=[replace(self.state,samples=self.state.samples[:-1]),
              replace(self.state,samples=(self.state.samples[0],)*6),
              replace(self.state,samples=tuple(replace(s,sent_monotonic=98.,received_monotonic=98.1) for s in self.state.samples),started_monotonic=98.,finished_monotonic=98.2)]
        for b in bads:self.assertFalse(self.check(self.supervisor(),state=b)['can_propose'])
    def test_boot_and_frame_identity_failure_latches(self):
        s=self.supervisor();self.assertFalse(self.check(s,boot='other')['can_propose'])
        self.assertFalse(self.check(s)['can_propose'])
        s=self.supervisor();self.assertTrue(self.check(s)['can_propose'])
        self.assertIn('duplicate_image',self.check(s)['reasons'])
    def test_post_motion_requires_fresh_image(self):
        s=self.supervisor();f,obs=self.inputs()
        r=s.check(snapshot=self.state,observation=obs,features=f,boot_id='boot',motion_sent_monotonic=99.95,previous=obs)
        self.assertFalse(r['can_propose']);self.assertIn('no_post_motion_image',r['reasons'])
    def test_changed_frame_id_does_not_refresh_timestamp(self):
        s=self.supervisor();self.assertTrue(self.check(s)['can_propose'])
        f,obs=self.inputs();r=self.check(s,f=replace(f,frame_id='another'))
        self.assertIn('nonadvancing_image_timestamp',r['reasons'])
    def test_post_motion_rejects_pre_motion_hardware(self):
        f,obs=self.inputs()
        r=self.supervisor().check(snapshot=self.state,observation=obs,features=f,boot_id='boot',
            motion_sent_monotonic=99.85,previous=replace(obs,stamp=99.8,error_xy_px=(30.,30.)))
        self.assertIn('no_post_motion_hardware_measurement',r['reasons'])
    def test_image_observation_stamp_binding(self):
        f,obs=self.inputs();r=self.check(self.supervisor(),obs=replace(obs,stamp=99.91))
        self.assertIn('image_observation_binding_mismatch',r['reasons'])


if __name__=='__main__':unittest.main(verbosity=2)
