import unittest
from arm_visual_servo_external.protocol.static_read_acceptance import audit_static_reads

class StaticReadAcceptanceTests(unittest.TestCase):
    def rows(self):
        return [{'servo_id':i,'command':'position','status':'matching_reply_received',
                 'wire_id_command_matched':True,'target_cache_used':False,
                 'automatic_retry_allowed':False,'source':'matching_hardware_reply',
                 'value':500+i,'sent_monotonic':float(n),'received_monotonic':float(n)+.01,
                 'session_id':'s','boot_id':'boot','owner_pid':20,'sequence':n,
                 'hardware_sample_freshness_proven':False,
                 'offset_write':False,'motion_write':False}
                for n,i in enumerate((6,5,4,3,2,1),1)]
    def test_valid_result_passes_but_not_pose_proof(self):
        r=audit_static_reads(self.rows(),boot_id='boot',owner_pid=20,session_id='s')
        self.assertTrue(r['accepted']);self.assertEqual(r['values_id6_to_id1'],[506,505,504,503,502,501])
        self.assertTrue(r['records_are_sequential_not_synchronous']);self.assertFalse(r['hardware_pose_physically_verified'])
    def test_wrong_order_cache_retry_and_offset_reject(self):
        rows=self.rows();rows[0]['servo_id']=5;rows[1]['target_cache_used']=True;rows[2]['automatic_retry_allowed']=True;rows[3]['offset_write']=True
        r=audit_static_reads(rows,boot_id='boot',owner_pid=20,session_id='s')
        self.assertFalse(r['accepted']);self.assertIn('read_0_order_invalid',r['reasons']);self.assertIn('read_3_write_side_effect_flag',r['reasons'])
    def test_cross_session_owner_sequence_and_time_rejected(self):
        rows=self.rows();rows[2]['session_id']='other';rows[3]['owner_pid']=99;rows[4]['sequence']=99;rows[5]['received_monotonic']=1.
        r=audit_static_reads(rows,boot_id='boot',owner_pid=20,session_id='s')
        self.assertFalse(r['accepted']);self.assertIn('read_4_session_mismatch',r['reasons']);self.assertIn('read_3_owner_mismatch',r['reasons']);self.assertIn('cross_read_time_not_strictly_increasing',r['reasons'])
    def test_freshness_overclaim_rejected(self):
        rows=self.rows();rows[0]['hardware_sample_freshness_proven']=True
        self.assertIn('read_6_freshness_overclaim',audit_static_reads(rows,boot_id='boot',owner_pid=20,session_id='s')['reasons'])
    def test_missing_and_malformed_records_fail_closed(self):
        r=audit_static_reads(self.rows()[:5],boot_id='boot',owner_pid=20,session_id='s')
        self.assertFalse(r['accepted'])
        rows=self.rows();rows[0]['source']='target_cache';rows[0]['received_monotonic']=rows[0]['sent_monotonic']
        r=audit_static_reads(rows,boot_id='boot',owner_pid=20,session_id='s')
        self.assertIn('read_6_source_invalid',r['reasons']);self.assertIn('read_6_timestamps_invalid',r['reasons'])
    def test_metadata_required(self):
        r=audit_static_reads(self.rows(),boot_id='',owner_pid=0,session_id='')
        self.assertFalse(r['accepted']);self.assertFalse(r['motion_authorized'])

if __name__=='__main__':unittest.main(verbosity=2)
