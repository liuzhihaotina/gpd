import unittest
from arm_visual_servo_external.runtime.runtime_guard import (BoundedWatchdog, InstanceBinding, InstanceIdentity,
                           ManualRecoveryEvidence, RuntimeGuard, RuntimePhase,
                           WatchdogState, review_manual_recovery)


class Clock:
    def __init__(self): self.value=0.
    def __call__(self): return self.value
    def advance(self, seconds): self.value += seconds


def identity(*, start=10, handle='h', owns=False, module='b'*64):
    return InstanceIdentity(42,'boot',start,'a'*64,module,'c'*64,handle,owns)


class RuntimeGuardTests(unittest.TestCase):
    def setUp(self):
        self.clock=Clock()
        self.guard=RuntimeGuard(identity(),clock=self.clock)

    def test_instance_binding_rejects_pid_reuse_and_handle_change(self):
        binding=InstanceBinding(identity())
        self.assertTrue(binding.verify(identity(),target_owner=False))
        self.assertFalse(binding.verify(identity(start=11),target_owner=False))
        self.assertEqual(binding.fault,'owner_start_ticks_changed')
        binding=InstanceBinding(identity())
        self.assertFalse(binding.verify(identity(handle='other'),target_owner=False))
        self.assertEqual(binding.fault,'owner_handle_changed')

    def test_watchdog_bounds_expiry_and_never_restarts(self):
        watchdog=BoundedWatchdog(clock=self.clock,max_timeout_s=.8)
        watchdog.arm('read',.3)
        self.clock.advance(.31)
        self.assertFalse(watchdog.poll())
        self.assertEqual(watchdog.state,WatchdogState.EXPIRED)
        self.assertFalse(watchdog.cancel())
        with self.assertRaises(ValueError): watchdog.arm('too-long',.81)

    def test_static_guard_binds_park_open_and_strict_six_reads(self):
        parked=identity(owns=False)
        opened=identity(owns=True)
        self.assertEqual(self.guard.observe_parked(parked)['phase'],'PARKED')
        self.assertEqual(self.guard.observe_open(opened)['phase'],'OWNER_OPEN')
        for sequence,servo_id in enumerate((6,5,4,3,2,1),1):
            self.assertEqual(self.guard.begin_read(servo_id,opened)['phase'],'READ_PENDING')
            self.clock.advance(.01)
            result=self.guard.finish_read(servo_id,opened,matched=True,status='matching_reply_received')
            self.assertEqual(result['phase'],'OWNER_OPEN')
        self.assertEqual(self.guard.read_index,6)
        self.assertFalse(self.guard.report()['motion_authorized'])

    def test_bad_read_holds_and_does_not_accept_next_axis(self):
        opened=identity(owns=True)
        self.guard.observe_parked(identity(owns=False));self.guard.observe_open(opened)
        self.guard.begin_read(6,opened)
        result=self.guard.finish_read(6,opened,matched=False,status='timeout')
        self.assertEqual(result['phase'],'HOLD')
        self.assertTrue(result['close_required'])
        self.assertEqual(self.guard.begin_read(5,opened)['phase'],'HOLD')

    def test_expired_watchdog_holds(self):
        opened=identity(owns=True)
        self.guard.observe_parked(identity(owns=False));self.guard.observe_open(opened)
        self.guard.begin_read(6,opened);self.clock.advance(.31)
        self.assertEqual(self.guard.poll()['phase'],'HOLD')
        self.assertEqual(self.guard.fault,'watchdog_expired')

    def test_instance_change_holds_before_read(self):
        self.guard.observe_parked(identity(owns=False));self.guard.observe_open(identity(owns=True))
        changed=identity(start=11,owns=True)
        self.assertEqual(self.guard.begin_read(6,changed)['phase'],'HOLD')
        self.assertEqual(self.guard.fault,'owner_start_ticks_changed')

    def test_cancel_requires_close_and_never_kills_or_resumes(self):
        opened=identity(owns=True)
        self.guard.observe_parked(identity(owns=False));self.guard.observe_open(opened)
        self.assertEqual(self.guard.request_cancel('operator')['phase'],'CANCEL_REQUESTED')
        self.assertFalse(self.guard.report()['auto_kill_allowed'])
        self.assertEqual(self.guard.begin_close()['phase'],'CLOSING')
        self.assertEqual(self.guard.observe_closed(target_fd_clear=True)['phase'],'CLOSED')
        report=self.guard.report()
        self.assertFalse(report['auto_resume_allowed'])
        self.assertFalse(report['read_allowed'])

    def test_close_fd_gap_holds(self):
        opened=identity(owns=True)
        self.guard.observe_parked(identity(owns=False));self.guard.observe_open(opened)
        self.guard.begin_close()
        self.assertEqual(self.guard.observe_closed(target_fd_clear=False)['phase'],'HOLD')
        self.assertEqual(self.guard.fault,'target_fd_release_unverified')

    def test_manual_recovery_is_review_only(self):
        evidence=ManualRecoveryEvidence(True,True,True,True,True,True)
        result=review_manual_recovery(evidence)
        self.assertTrue(result['reviewable'])
        self.assertFalse(result['restart_allowed'])
        self.assertFalse(result['fault_clear_allowed'])
        bad=review_manual_recovery(ManualRecoveryEvidence(True,True,False,True,True,True))
        self.assertFalse(bad['reviewable'])


if __name__=='__main__': unittest.main(verbosity=2)
