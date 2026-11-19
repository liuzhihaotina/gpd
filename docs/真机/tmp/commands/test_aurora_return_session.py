#!/usr/bin/env python3
"""Session validation tests using explicitly synthetic capture fixtures."""
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from assess_aurora_return_session import load_bundle,run_session,HOME


def bundle(root,name,start=100,*,settled=True):
    folder=root/name;folder.mkdir()
    frames=[]
    for i in range(10):
        image=f'{i}.png';cloud=f'{i}.npz'
        (folder/image).write_bytes(b'synthetic image fixture, not physical evidence')
        (folder/cloud).write_bytes(b'synthetic cloud fixture')
        feedback={str(sid):{'pulse':p,'receipt_age_s':.01}
                  for sid,p in zip((6,5,4,3,2,1),HOME)}
        frames.append({'image':image,'cloud':cloud,
            'image_sha256':hashlib.sha256((folder/image).read_bytes()).hexdigest(),
            'feedback_before':feedback,'feedback_after':feedback,
            'rgb_cloud_gap_s':0.,'rgb_info_gap_s':.01,
            'rgb_header':{'stamp':[start,i*100000000]},
            'camera_info':{'width':640,'height':400,'distortion_model':'plumb_bob',
                           'K':[1]*9,'D':[0]*5}})
    report={'schema':'aurora-marker-stable-bundle-v2','servo_command_sent':False,
        'quality':{'accepted':True},'expected_id6_to_id1':HOME,
        'camera_config_sha256':'synthetic-hash','frames':frames,
        'settle_required_s':10 if settled else 0,'settle_feedback_observed_s':10 if settled else 0}
    (folder/'report.json').write_text(json.dumps(report))
    return folder


def flow(*args):
    return {'schema':'aurora-return-tiled-flow-v1','measurement_available':True,
            'accepted_tile_shift_median_px':.02}


class SessionTests(unittest.TestCase):
    def test_static_only_never_authorizes_motion_or_claims_return(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);dirs=[bundle(root,f's{i}',100+i*20) for i in range(3)]
            with patch('assess_aurora_return_session.compare',side_effect=flow):
                r=run_session(dirs,[],Path('/unused'),root/'out')
            self.assertTrue(r['static_baseline']['stable'])
            self.assertEqual(r['return_capture_bundles_compared'],0)
            self.assertFalse(r['execution_allowed'])
            self.assertFalse(r['independent_arrival_motion_history_verified'])

    def test_same_capture_cannot_be_counted_three_times(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);p=bundle(root,'s')
            with self.assertRaisesRegex(ValueError,'reused'):
                run_session([p,p,p],[],Path('/unused'),root/'out')

    def test_missing_settle_or_stale_feedback_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);p=bundle(root,'s',settled=False)
            with self.assertRaisesRegex(ValueError,'settle'):load_bundle(p)
            p=bundle(root,'fresh');r=json.loads((p/'report.json').read_text())
            r['frames'][0]['feedback_after']['1']['receipt_age_s']=1.1
            (p/'report.json').write_text(json.dumps(r))
            with self.assertRaisesRegex(ValueError,'feedback'):load_bundle(p)

    def test_insufficient_texture_stops_before_arrival_processing(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);dirs=[bundle(root,f's{i}',100+i*20) for i in range(3)]
            with patch('assess_aurora_return_session.compare',return_value={'measurement_available':False}):
                r=run_session(dirs,[root/'not-yet-captured'],Path('/unused'),root/'out')
            self.assertEqual(r['stop_reason'],'static_baseline_measurement_unavailable')
            self.assertEqual(len(r['arrivals']),0)

    def test_first_anomaly_stops_before_later_captures(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);dirs=[bundle(root,f's{i}',100+i*20) for i in range(3)]
            ret=bundle(root,'return',200)
            def measured(tracker,ref,image,out):
                r=flow();r['accepted_tile_shift_median_px']=2. if image.parent==ret else .02
                return r
            with patch('assess_aurora_return_session.compare',side_effect=measured):
                r=run_session(dirs,[ret,root/'not-yet-captured'],Path('/unused'),root/'out')
            self.assertEqual(r['stop_reason'],'arrival_0_return_inconsistency')
            self.assertEqual(len(r['arrivals']),1)

    def test_tampered_rgb_and_nonfinite_sync_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            p=bundle(Path(d),'s');(p/'0.png').write_bytes(b'changed')
            with self.assertRaisesRegex(ValueError,'hash'):load_bundle(p)
            p=bundle(Path(d),'s2');r=json.loads((p/'report.json').read_text())
            r['frames'][0]['rgb_cloud_gap_s']=float('nan')
            (p/'report.json').write_text(json.dumps(r))
            with self.assertRaisesRegex(ValueError,'synchronized'):load_bundle(p)


if __name__=='__main__':
    unittest.main()
