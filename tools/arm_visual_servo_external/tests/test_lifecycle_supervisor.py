import unittest
from arm_visual_servo_external.runtime.lifecycle_supervisor import StaticHandoverPolicy,ProcessIdentity,Phase

H='a'*64;M='b'*64;E='c'*64;N='d'*64;X='e'*64

class HandoverTests(unittest.TestCase):
    def setUp(self):
        self.p=StaticHandoverPolicy();self.boot='boot-1'
        self.old=ProcessIdentity(10,self.boot,H,M,True,100,X)
        self.up=(ProcessIdentity(11,self.boot,H,M,False,101,X),ProcessIdentity(12,self.boot,H,M,False,102,X))
        self.external=ProcessIdentity(20,self.boot,E,N,True,200,X)
    def to_port_released(self):
        self.assertTrue(self.p.identify_original(boot_id=self.boot,owner=self.old,upstream=self.up)['allowed'])
        self.assertTrue(self.p.observe_quiesced(remaining_pids=[99],boot_id=self.boot)['allowed'])
        self.assertTrue(self.p.observe_port_released(open_fd_owners=[],boot_id=self.boot)['allowed'])
    def to_authorized(self):
        self.to_port_released()
        return self.p.authorize_static_owner_start(authorization_id='approval-1',mode='static_read_only',owner_argv_sha256=E,owner_module_sha256=N,owner_start_ticks=200,owner_exe_sha256=X)
    def to_external(self):
        self.to_authorized()
        return self.p.observe_external_owner(boot_id=self.boot,owner=self.external,open_fd_owners=[20],live_action_enabled=False)
    def test_no_io_ideal_static_sequence_reads_each_id_once(self):
        self.to_external()
        for sid in (6,5,4,3,2,1):
            r=self.p.next_static_read_id(boot_id=self.boot,current_open_fd_owners=[20])
            self.assertEqual(r['servo_id'],sid);self.assertFalse(r['hardware_io_performed']);self.assertFalse(r['retry_allowed'])
            result=self.p.record_read_outcome(servo_id=sid,matched=True,status='matching_reply_received')
            self.assertFalse(result['io_performed'])
        self.assertEqual(self.p.phase,Phase.STATIC_READS_COMPLETE)
    def test_order_enforced(self):
        self.assertEqual(self.p.next_static_read_id(boot_id=self.boot,current_open_fd_owners=[] )['phase'],'HOLD')
    def test_original_pid_remaining_blocks(self):
        self.p.identify_original(boot_id=self.boot,owner=self.old,upstream=self.up)
        r=self.p.observe_quiesced(remaining_pids=[10],boot_id=self.boot)
        self.assertEqual(r['reason'],'original_or_upstream_process_still_running')
    def test_port_fd_blocks_transition(self):
        self.p.identify_original(boot_id=self.boot,owner=self.old,upstream=self.up)
        self.p.observe_quiesced(remaining_pids=[],boot_id=self.boot)
        self.assertEqual(self.p.observe_port_released(open_fd_owners=[10],boot_id=self.boot)['reason'],'serial_fd_still_owned')
    def test_explicit_static_auth_only(self):
        self.to_port_released()
        self.assertEqual(self.p.authorize_static_owner_start(authorization_id='',mode='static_read_only',owner_argv_sha256=E,owner_module_sha256=N,owner_start_ticks=200,owner_exe_sha256=X)['reason'],'explicit_authorization_id_required')
    def test_action_path_or_mode_rejected(self):
        self.to_port_released()
        r=self.p.authorize_static_owner_start(authorization_id='x',mode='motion',owner_argv_sha256=E,owner_module_sha256=N,owner_start_ticks=200,owner_exe_sha256=X)
        self.assertEqual(r['reason'],'static_read_only_mode_required')
    def test_owner_hash_and_unique_fd_required(self):
        self.to_authorized()
        bad=ProcessIdentity(20,self.boot,'f'*64,N,True,200,X)
        self.assertEqual(self.p.observe_external_owner(boot_id=self.boot,owner=bad,open_fd_owners=[20],live_action_enabled=False)['reason'],'external_owner_hash_mismatch')
        self.p=StaticHandoverPolicy();self.to_authorized()
        self.assertEqual(self.p.observe_external_owner(boot_id=self.boot,owner=self.external,open_fd_owners=[19,20],live_action_enabled=False)['reason'],'serial_not_exclusively_owned_by_external_owner')
    def test_boot_change_and_motion_enabled_hold(self):
        self.to_authorized()
        self.assertEqual(self.p.observe_external_owner(boot_id='other',owner=self.external,open_fd_owners=[20],live_action_enabled=False)['reason'],'boot_changed')
        self.p=StaticHandoverPolicy();self.to_authorized()
        self.assertEqual(self.p.observe_external_owner(boot_id=self.boot,owner=self.external,open_fd_owners=[20],live_action_enabled=True)['reason'],'live_action_path_enabled')
    def test_read_failure_latches_no_retry(self):
        self.to_external();self.p.next_static_read_id(boot_id=self.boot,current_open_fd_owners=[20])
        self.assertEqual(self.p.record_read_outcome(servo_id=6,matched=False,status='timeout')['reason'],'static_read_failed_no_retry')
        self.assertEqual(self.p.phase,Phase.HOLD)
        self.assertEqual(self.p.next_static_read_id(boot_id=self.boot,current_open_fd_owners=[20])['phase'],'HOLD')
    def test_next_read_requires_prior_outcome(self):
        self.to_external()
        self.p.next_static_read_id(boot_id=self.boot,current_open_fd_owners=[20])
        r=self.p.next_static_read_id(boot_id=self.boot,current_open_fd_owners=[20])
        self.assertEqual(r['reason'],'prior_read_outcome_missing_no_next_permit')
        self.assertEqual(self.p.read_index,1)
    def test_duplicate_outcome_latches(self):
        self.to_external()
        self.p.next_static_read_id(boot_id=self.boot,current_open_fd_owners=[20])
        self.p.record_read_outcome(servo_id=6,matched=True,status='matching_reply_received')
        self.assertEqual(self.p.record_read_outcome(servo_id=6,matched=True,status='matching_reply_received')['reason'],'read_outcome_out_of_order')
    def test_wrong_response_id_latches(self):
        self.to_external();self.p.next_static_read_id(boot_id=self.boot,current_open_fd_owners=[20])
        self.assertEqual(self.p.record_read_outcome(servo_id=5,matched=True,status='matching_reply_received')['reason'],'read_outcome_id_mismatch')
    def test_owner_change_mid_sequence_latches(self):
        self.to_external()
        self.assertEqual(self.p.next_static_read_id(boot_id=self.boot,current_open_fd_owners=[99])['reason'],'serial_owner_changed')
    def test_rollback_never_auto_resumes_old_owner(self):
        self.to_external();r=self.p.rollback_policy()
        self.assertFalse(r['old_owner_auto_resume']);self.assertFalse(r['motion_allowed'])
    def test_duplicates_pid_rejected(self):
        dupe=(self.up[0],ProcessIdentity(11,self.boot,H,M,False,103,X))
        self.assertEqual(self.p.identify_original(boot_id=self.boot,owner=self.old,upstream=dupe)['reason'],'upstream_process_identity_invalid')
    def test_missing_start_ticks_or_exe_hash_rejected(self):
        bad=ProcessIdentity(10,self.boot,H,M,True,0,X)
        self.assertEqual(self.p.identify_original(boot_id=self.boot,owner=bad,upstream=self.up)['reason'],'original_owner_identity_or_hash_invalid')
        self.p=StaticHandoverPolicy()
        bad=ProcessIdentity(10,self.boot,H,M,True,100,'bad')
        self.assertEqual(self.p.identify_original(boot_id=self.boot,owner=bad,upstream=self.up)['reason'],'original_owner_identity_or_hash_invalid')
    def test_pid_reuse_with_different_start_instance_rejected_before_external(self):
        self.to_port_released()
        self.p.authorize_static_owner_start(authorization_id='x',mode='static_read_only',owner_argv_sha256=E,owner_module_sha256=N,owner_start_ticks=200,owner_exe_sha256=X)
        reused=ProcessIdentity(20,self.boot,E,N,True,201,X)
        # Identity is valid as a process, but expected owner hash is insufficient
        # to prove same start instance; caller must bind approved start_ticks.
        self.assertEqual(self.p.observe_external_owner(boot_id=self.boot,owner=reused,open_fd_owners=[20],live_action_enabled=False)['reason'],'external_owner_start_instance_mismatch')

if __name__=='__main__':unittest.main(verbosity=2)
