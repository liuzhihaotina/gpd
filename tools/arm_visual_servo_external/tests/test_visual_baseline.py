"""RGB baseline audit tests: all records are synthetic, never a live permit."""
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import tempfile
import unittest

from PIL import Image

from arm_visual_servo_external.vision.visual_baseline import (
    CAPTURE_SCHEMA, STATE_SCHEMA, audit_visual_baseline,
)
from arm_visual_servo_external.tools.replay.replay_visual_baseline import run


class VisualBaselineTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        root=Path(self.tmp.name)
        self.image=root/'synthetic.png'
        import numpy as np
        rgb=np.full((100,120,3),180,np.uint8)
        rgb[25:45,50:70]=[200,0,0]
        rgb[75:93,20:40]=20
        rgb[75:93,80:100]=20
        Image.fromarray(rgb).save(self.image)
        sha=hashlib.sha256(self.image.read_bytes()).hexdigest()
        self.capture={'schema':CAPTURE_SCHEMA,'source':'camera_live_capture_monotonic',
                      'clock_domain':'linux_monotonic_same_boot',
                      'session_id':'FAKE-S','boot_id':'FAKE-BOOT','frame_id':'frame-A',
                      'image_sha256':sha,'width':120,'height':100,'encoding':'rgb8',
                      'captured_monotonic':10.2,'received_monotonic':10.22}
        self.state={'schema':STATE_SCHEMA,'synthetic':False,'test_only':False,
                    'origin':'external_static_owner',
                    'session_id':'FAKE-S','boot_id':'FAKE-BOOT','owner_pid':123,
                    'close':{'thread_exited':True,'fd_clear':True,'process_exited':True},
                    'reads':[{'servo_id':sid,'command':'position','status':'matching_reply_received',
                              'wire_id_command_matched':True,'target_cache_used':False,
                              'automatic_retry_allowed':False,'source':'matching_hardware_reply',
                              'value':500+sid,'sent_monotonic':9.+n*.1,
                              'received_monotonic':9.02+n*.1,'session_id':'FAKE-S',
                              'boot_id':'FAKE-BOOT','owner_pid':123,'sequence':n+1,
                              'hardware_sample_freshness_proven':False,
                              'offset_write':False,'motion_write':False}
                             for n,sid in enumerate((6,5,4,3,2,1))]}

    def audit(self,capture=None,state=None):
        return audit_visual_baseline(self.image,capture=self.capture if capture is None else capture,
                                     state=self.state if state is None else state)

    def test_archived_rgb_without_real_record_holds_and_reports_proxy(self):
        image=Path('/ws/docs/真机/tmp/data/visual_approach_observation_20261023_123202/rgb.png')
        row=audit_visual_baseline(image)
        self.assertEqual(row['status'],'HOLD')
        self.assertIn('six_axis_static_read_record_missing',row['reasons'])
        self.assertIn('same_session_monotonic_rgb_capture_record_missing',row['reasons'])
        self.assertTrue(row['object_center_xy_px'])
        self.assertTrue(row['gripper_proxy_center_xy_px'])
        self.assertFalse(row['proxy_complete_visible'])
        self.assertFalse(row['proxy_is_grasp_or_contact_center'])
        self.assertFalse(row['local_jacobian_qualified'])
        self.assertFalse(row['descent_allowed'])
        self.assertFalse(row['hardware_queried'])

    def test_claimed_metadata_only_structural_never_live(self):
        row=self.audit()
        self.assertEqual(row['status'],'STRUCTURAL_BASELINE_REVIEW_ONLY')
        self.assertEqual(row['reasons'],[])
        self.assertEqual(row['proxy_error_xy_px'],(0.,-50.5))
        self.assertFalse(row['camera_and_hardware_provenance_authenticated'])
        self.assertFalse(row['current_live_freshness_proven'])
        for key in ('motion_authorized','tracking_execution_allowed',
                    'descent_allowed','close_allowed','grasp_allowed'):
            self.assertFalse(row[key])

    def test_missing_or_fake_reply_never_qualifies(self):
        row=audit_visual_baseline(self.image,capture=self.capture,state=None)
        self.assertIn('six_axis_static_read_record_missing',row['reasons'])
        for change,reason in ((lambda x:x.update(synthetic=True),'static_read_synthetic_or_origin_invalid'),
                              (lambda x:x['reads'][0].update(source='target_cache'),
                               'six_axis_static_read_audit_failed'),
                              (lambda x:x['close'].update(fd_clear=False),
                               'owner_close_release_unverified'),
                              (lambda x:x.update(boot_id='DIFFERENT'),
                               'camera_static_session_or_boot_mismatch'),
                              (lambda x:x['reads'][1].update(servo_id=6),
                               'six_axis_static_read_audit_failed')):
            state=deepcopy(self.state)
            change(state)
            self.assertIn(reason,self.audit(state=state)['reasons'])

    def test_image_hash_time_and_session_mismatch_hold(self):
        for change,reason in ((lambda x:x.update(image_sha256='0'*64),'camera_rgb_bytes_or_shape_mismatch'),
                              (lambda x:x.update(session_id='other'),'camera_static_session_or_boot_mismatch'),
                              (lambda x:x.update(captured_monotonic=8.),
                               'camera_monotonic_time_invalid'),
                              (lambda x:x.update(captured_monotonic=9.52,received_monotonic=9.55),
                               'rgb_not_new_after_static_reads_or_unpaired')):
            capture=deepcopy(self.capture)
            change(capture)
            self.assertIn(reason,self.audit(capture=capture)['reasons'])

    def test_replay_cli_writes_hold_without_assigning_clock(self):
        out=Path(self.tmp.name)/'result'
        row=run(self.image,out)
        self.assertEqual(row['status'],'HOLD')
        self.assertFalse(row['capture_record_supplied'])
        self.assertEqual(json.loads((out/'result.json').read_text())['status'],'HOLD')


if __name__=='__main__':unittest.main(verbosity=2)
