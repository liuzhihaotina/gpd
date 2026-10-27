import unittest
from arm_visual_servo_external.runtime.handover_preflight import evaluate

class PreflightTests(unittest.TestCase):
    def setUp(self):
        self.original={'pid':10,'start_ticks':100,'boot_id':'b','argv_sha256':'a'*64,'module_sha256':'b'*64,'exe_sha256':'c'*64}
        self.external={'pid':20,'start_ticks':200,'boot_id':'b','argv_sha256':'d'*64,'module_sha256':'e'*64,'exe_sha256':'f'*64}
        self.fd={'scan_complete':True,'owners':[],'serial_exclusivity_proven':False,'observation_is_atomic':False}
        self.lock={'held_by_current_process':True,'serial_exclusivity_proven':False}
        self.ledger={'integrity_valid':True,'active':'session','fault':None,'authorization_consumed':True}
    def good(self):
        return evaluate(boot_id='b',session_id='session',original_identity=self.original,upstream_identities=[],remaining_original_pids=[],fd_audit=self.fd,lock_status=self.lock,ledger_status=self.ledger,mode='static_read_only',live_action_enabled=False,external_owner=self.external,policy_phase='STATIC_START_AUTHORIZED')
    def test_good_is_static_read_only_only(self):
        r=self.good();self.assertTrue(r['accepted']);self.assertFalse(r['hardware_io_allowed']);self.assertFalse(r['motion_enabled']);self.assertTrue(r['static_reads_allowed']);self.assertFalse(r['auto_resume_allowed'])
    def test_any_missing_or_overclaim_holds(self):
        cases=[('fd_audit',{'scan_complete':False,'owners':[],'serial_exclusivity_proven':False,'observation_is_atomic':False}),('lock',{'held_by_current_process':False,'serial_exclusivity_proven':False}),('ledger',{'integrity_valid':True,'active':'other','fault':None,'authorization_consumed':True})]
        for which,value in cases:
            kw={'fd_audit':self.fd,'lock_status':self.lock,'ledger_status':self.ledger};kw[which+'_status' if which in ('lock','ledger') else which]=value
            r=evaluate(boot_id='b',session_id='session',original_identity=self.original,upstream_identities=[],remaining_original_pids=[],mode='static_read_only',live_action_enabled=False,external_owner=self.external,policy_phase='STATIC_START_AUTHORIZED',**kw)
            self.assertFalse(r['accepted'],which)
    def test_old_process_and_live_mode_hold(self):
        r=evaluate(boot_id='b',session_id='session',original_identity=self.original,upstream_identities=[],remaining_original_pids=[10],fd_audit=self.fd,lock_status=self.lock,ledger_status=self.ledger,mode='motion',live_action_enabled=True,external_owner=self.external,policy_phase='STATIC_START_AUTHORIZED')
        self.assertFalse(r['accepted']);self.assertIn('original_process_still_present',r['reasons']);self.assertIn('live_action_path_enabled',r['reasons'])
    def test_fd_owner_and_fault_hold(self):
        fd=dict(self.fd);fd['owners']=[{'pid':99}];ledger=dict(self.ledger);ledger['fault']='timeout'
        r=evaluate(boot_id='b',session_id='session',original_identity=self.original,upstream_identities=[],remaining_original_pids=[],fd_audit=fd,lock_status=self.lock,ledger_status=ledger,mode='static_read_only',live_action_enabled=False,external_owner=self.external,policy_phase='STATIC_START_AUTHORIZED')
        self.assertFalse(r['accepted']);self.assertIn('serial_target_has_fd_owner',r['reasons']);self.assertIn('ledger_persistent_fault',r['reasons'])
    def test_session_must_be_consumed_and_active_for_this_run(self):
        for active in (None,'another-session'):
            self.ledger['active']=active
            r=self.good()
            self.assertFalse(r['accepted'])
            self.assertIn('ledger_session_mismatch',r['reasons'])
        self.ledger['active']='session'
        self.assertTrue(self.good()['accepted'])
    def test_invalid_identity_values_and_missing_fault_evidence_rejected(self):
        self.external['pid']=0
        self.assertIn('external_owner_identity_invalid',self.good()['reasons'])
        self.external['pid']=20
        self.original['exe_sha256']='not-a-hash'
        self.assertIn('original_identity_invalid',self.good()['reasons'])
        del self.ledger['fault']
        self.assertIn('ledger_fault_evidence_missing',self.good()['reasons'])
    def test_no_input_means_hold(self):
        r=evaluate(boot_id='',session_id='',original_identity=None,upstream_identities=None,remaining_original_pids=None,fd_audit=None,lock_status=None,ledger_status=None,mode='static_read_only',live_action_enabled=False)
        self.assertFalse(r['accepted']);self.assertFalse(r['static_reads_allowed'])

if __name__=='__main__':unittest.main(verbosity=2)
