"""Action-pair review: synthetic records prove structure, never actual motion."""
from copy import deepcopy
import hashlib
from pathlib import Path
import tempfile
import unittest

import numpy as np
from PIL import Image

from arm_visual_servo_external.vision.visual_action_pair import (
    ACTION_SCHEMA, STATE_SCHEMA, audit_action_pair,
)
from arm_visual_servo_external.vision.visual_baseline import CAPTURE_SCHEMA
from arm_visual_servo_external.vision.local_image_response import fit_local_jacobian


class VisualActionPairTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name)
        self.before=self._image('before.png',0)
        self.after=self._image('after.png',2)
        self.bc=self._capture(self.before,'before',10.55,10.57)
        self.ac=self._capture(self.after,'after',12.36,12.38)
        self.bs=self._state(10.,{i:500 for i in range(1,7)})
        self.astate=self._state(11.8,{**{i:500 for i in range(1,7)},6:501})
        self.action={'schema':ACTION_SCHEMA,'mode':'high_altitude_probe_only',
                     'servo_id':6,'delta':1,'target_pulse':501,
                     'duration_s':1.,'sent_monotonic':10.70,
                     'authorization_id':'FAKE-MOTION-AUTH',
                     'source_static_authorization_id':'FAKE-STATIC-AUTH',
                     'session_id':'FAKE-S','boot_id':'FAKE-BOOT',
                     'write_returned':True,'send_uncertain':False,
                     'motion_write_count':1,'height_clearance_independently_verified':True,
                     'offset_write':False,
                     'gripper_write':False,'wrist_write':False,
                     'retry_performed':False,
                     'close':{'thread_exited':True,'fd_clear':True,
                              'process_exited':True,'verified_monotonic':12.5}}

    def _image(self,name,x_shift):
        p=self.root/name
        im=np.full((100,120,3),180,np.uint8)
        im[25:45,50+x_shift:70+x_shift]=[200,0,0]
        im[75:93,20:40]=20;im[75:93,80:100]=20
        Image.fromarray(im).save(p)
        return p

    def _capture(self,path,frame,start,received):
        return {'schema':CAPTURE_SCHEMA,'source':'camera_live_capture_monotonic',
                'clock_domain':'linux_monotonic_same_boot',
                'session_id':'FAKE-S','boot_id':'FAKE-BOOT','frame_id':frame,
                'camera_id':'FAKE-CAM','object_id':'FAKE-OBJECT',
                'reference_id':'FAKE-PROXY',
                'image_sha256':hashlib.sha256(path.read_bytes()).hexdigest(),
                'width':120,'height':100,'encoding':'rgb8',
                'captured_monotonic':start,'received_monotonic':received}

    def _state(self,start,values):
        return {'schema':STATE_SCHEMA,'origin':'separately_authorized_motion_owner_review_record',
                'device_path':'/dev/rrc','synthetic':False,'test_only':False,
                'session_id':'FAKE-S','boot_id':'FAKE-BOOT','owner_pid':4321,
                'reads':[{'servo_id':sid,'command':'position',
                          'status':'matching_reply_received',
                          'wire_id_command_matched':True,
                          'target_cache_used':False,'automatic_retry_allowed':False,
                          'source':'matching_hardware_reply','value':values[sid],
                          'sent_monotonic':start+n*.1,
                          'received_monotonic':start+.02+n*.1,
                          'session_id':'FAKE-S','boot_id':'FAKE-BOOT',
                          'owner_pid':4321,'sequence':n+1,
                          'hardware_sample_freshness_proven':False,
                          'offset_write':False,'motion_write':False}
                         for n,sid in enumerate((6,5,4,3,2,1))]}

    def review(self,**changes):
        args=dict(after_image=self.after,before_capture=self.bc,after_capture=self.ac,
                  before_state=self.bs,after_state=self.astate,action=self.action)
        args.update(changes)
        return audit_action_pair(self.before,**args)

    def test_claimed_complete_pair_only_structural_no_live_model(self):
        r=self.review()
        self.assertEqual(r['status'],'STRUCTURAL_ACTION_PAIR_REVIEW_ONLY')
        self.assertEqual(r['tracking_proxy_change_px'],(2.,0.))
        self.assertEqual(r['measured_delta_id_to_pulse']['6'],1)
        self.assertFalse(r['new_image_and_hardware_delta_verified'])
        self.assertFalse(r['action_record_authenticated'])
        self.assertFalse(r['model_usable_for_live_control'])
        for flag in ('motion_authorized','tracking_execution_allowed',
                     'descent_allowed','close_allowed','grasp_allowed',
                     'robot_contacted','motion_sent'):
            self.assertFalse(r[flag])

    def test_missing_post_action_evidence_holds(self):
        r=self.review(after_image=None,after_state=None,action=None)
        self.assertEqual(r['status'],'HOLD')
        for reason in ('after_rgb_missing','after_six_axis_record_missing',
                       'separate_high_probe_action_record_missing'):
            self.assertIn(reason,r['reasons'])

    def test_repeated_frame_and_bad_clock_hold(self):
        repeat=deepcopy(self.ac)
        repeat['frame_id']='before'
        r=self.review(after_image=self.before,after_capture=repeat)
        self.assertIn('after_rgb_not_independent_new_frame',r['reasons'])
        wrong=deepcopy(self.ac);wrong['captured_monotonic']=10.5
        r=self.review(after_capture=wrong)
        self.assertIn('after_rgb_capture_time_invalid',r['reasons'])
        self.assertIn('after_rgb_not_paired_after_state',r['reasons'])

    def test_cache_cross_session_wrong_axis_or_close_hold(self):
        changed=deepcopy(self.astate)
        changed['reads'][0]['source']='target_cache'
        self.assertIn('after_six_axis_audit_failed',self.review(after_state=changed)['reasons'])
        changed=deepcopy(self.astate)
        changed['session_id']='OTHER'
        self.assertIn('before_after_owner_or_session_changed',self.review(after_state=changed)['reasons'])
        changed=deepcopy(self.astate)
        changed['reads'][1]['value']=501
        self.assertIn('post_hardware_delta_not_one_axis_pulse',self.review(after_state=changed)['reasons'])
        changed=deepcopy(self.action)
        changed['close']['fd_clear']=False
        self.assertIn('motion_owner_close_release_unverified',self.review(action=changed)['reasons'])

    def test_static_read_authorization_cannot_replace_motion_authorization(self):
        action=deepcopy(self.action)
        action['authorization_id']=action['source_static_authorization_id']
        self.assertIn('separate_motion_authorization_record_missing',
                      self.review(action=action)['reasons'])
        action=deepcopy(self.action);action['send_uncertain']=True
        self.assertIn('high_probe_scope_or_write_evidence_invalid',
                      self.review(action=action)['reasons'])
        action=deepcopy(self.action);action['height_clearance_independently_verified']=False
        self.assertIn('high_probe_scope_or_write_evidence_invalid',
                      self.review(action=action)['reasons'])

    def test_replay_archived_rgb_has_finite_hold_reason_list(self):
        from arm_visual_servo_external.tools.replay.replay_visual_action_pair import run
        source=Path('/ws/docs/真机/tmp/data/visual_approach_observation_20261023_123202/rgb.png')
        result=run(source,self.root/'archived-audit')
        self.assertEqual(result['status'],'HOLD')
        self.assertEqual(result['reasons'],[
            'after_rgb_missing','after_six_axis_record_missing',
            'before_capture_missing','before_six_axis_record_missing',
            'separate_high_probe_action_record_missing'])
        self.assertFalse(result['motion_sent'])
        self.assertFalse(result['motion_authorized'])

    def test_multiaxis_or_large_pulse_fit_is_not_local_probe(self):
        records=[]
        for n,d in enumerate(((2,0),(0,1),(-1,0),(0,-1))):
            records.append({'source':'structural_pair_review_only',
                            'reference_id':'FAKE-PROXY','error_before_px':[1.,2.],
                            'error_after_px':[2.,3.],
                            'measured_delta_id_to_pulse':list(d),
                            'frame_before_id':f'b{n}','frame_after_id':f'a{n}',
                            'action_sent_stamp':float(n+1),
                            'frame_after_stamp':float(n+1.2)})
        r=fit_local_jacobian(records,ids=[6,5],reference_id='FAKE-PROXY')
        self.assertFalse(r['numeric_fit_valid'])
        self.assertIn('sample_0_not_single_axis_one_pulse',r['reasons'])
        records[0]['measured_delta_id_to_pulse']=[1,1]
        r=fit_local_jacobian(records,ids=[6,5],reference_id='FAKE-PROXY')
        self.assertIn('sample_0_not_single_axis_one_pulse',r['reasons'])

    def test_malformed_records_hold_without_exception(self):
        for field,value in (('frame_id',None),('frame_id',42),
                            ('captured_monotonic','bad'),('image_sha256',[])):
            with self.subTest(field=field):
                capture=deepcopy(self.ac)
                capture[field]=value
                r=self.review(after_capture=capture)
                self.assertEqual(r['status'],'HOLD')
                self.assertFalse(r['tracking_execution_allowed'])
        for key,value in (('reads',None),('reads',[None]*6),('boot_id',None)):
            with self.subTest(key=key):
                state=deepcopy(self.astate)
                state[key]=value
                r=self.review(after_state=state)
                self.assertEqual(r['status'],'HOLD')
                self.assertFalse(r['model_usable_for_live_control'])
        bad=deepcopy(self.action)
        bad['motion_write_count']=True
        self.assertIn('high_probe_scope_or_write_evidence_invalid',
                      self.review(action=bad)['reasons'])

    def test_invalid_fit_inputs_hold_without_throwing(self):
        for records,ids,reference in ((None,[6,5],'r'),
                                      ([{}]*3,[6,5],'r'),
                                      ([{}]*3,[6,6],'r'),
                                      ([{}]*3,[6,5],'')):
            with self.subTest(records=records,ids=ids,reference=reference):
                r=fit_local_jacobian(records,ids=ids,reference_id=reference)
                self.assertFalse(r['qualified'])
                self.assertFalse(r['numeric_fit_valid'])
                self.assertFalse(r['model_usable_for_live_control'])

    def test_source_string_cannot_qualify_numeric_jacobian(self):
        # This formerly returned qualified=True using only claimed source text.
        J=np.array([[2.,.5],[-.25,1.5]])
        records=[]
        for k,d in enumerate(((1,0),(0,1),(-1,0),(0,-1))):
            before=np.array([12.,-7.]);after=before+J@np.asarray(d)
            records.append({'source':'measured_hardware_action_and_new_image',
                            'reference_id':'FAKE-PROXY','error_before_px':before.tolist(),
                            'error_after_px':after.tolist(),
                            'measured_delta_id_to_pulse':list(d),
                            'frame_before_id':f'b{k}','frame_after_id':f'a{k}',
                            'action_sent_stamp':1.+k,'frame_after_stamp':1.2+k})
        r=fit_local_jacobian(records,ids=[6,5],reference_id='FAKE-PROXY')
        self.assertTrue(r['numeric_fit_valid'])
        self.assertFalse(r['qualified'])
        self.assertFalse(r['model_usable_for_live_control'])
        self.assertIn('input_provenance_not_authenticated',r['reasons'])


if __name__=='__main__':unittest.main(verbosity=2)
