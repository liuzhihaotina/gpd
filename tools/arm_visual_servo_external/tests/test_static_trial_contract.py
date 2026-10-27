import unittest
from arm_visual_servo_external.authorization.static_trial_contract import (HighProbePlan,StaticReadTrialPlan,
                                    validate_high_probe,validate_static_plan)

class ContractTests(unittest.TestCase):
    def static(self):
        return StaticReadTrialPlan('auth','boot',True,True,'static_read_only')
    def probe(self):
        return HighProbePlan('probe','static-session','boot','high_altitude_probe_only',6,1,2.)
    def test_static_plan_passes_without_motion_or_joint_state_authority(self):
        r=validate_static_plan(self.static());self.assertTrue(r['accepted']);self.assertTrue(r['contract_valid']);self.assertFalse(r['hardware_io_allowed']);self.assertFalse(r['motion_authorized']);self.assertFalse(r['auto_resume_allowed'])
    def test_static_plan_rejects_mixed_permissions(self):
        p=self.static()
        for field,value in (('offset_reads_allowed',True),('motion_writes_allowed',True),('near_action_authorized',True),('global_fd_audit_required',False)):
            self.assertFalse(validate_static_plan(__import__('dataclasses').replace(p,**{field:value}))['accepted'])
    def test_probe_passes_only_one_upstream_pulse(self):
        r=validate_high_probe(self.probe());self.assertTrue(r['accepted']);self.assertFalse(r['motion_authorized']);self.assertFalse(r['descent_allowed'])
    def test_probe_rejects_id2_close_descent_reverse_and_multiple_steps(self):
        p=self.probe()
        for field,value in (('servo_id',2),('delta',2),('descent_allowed',True),('gripper_allowed',True),('auto_reverse_allowed',True),('max_steps',2)):
            self.assertFalse(validate_high_probe(__import__('dataclasses').replace(p,**{field:value}))['accepted'])
    def test_probe_requires_static_session_and_new_data(self):
        p=self.probe()
        for field,value in (('source_static_session_id',''),('requires_before_snapshot',False),('requires_after_snapshot',False),('requires_after_rgb',False)):
            self.assertFalse(validate_high_probe(__import__('dataclasses').replace(p,**{field:value}))['accepted'])

if __name__=='__main__':unittest.main(verbosity=2)
