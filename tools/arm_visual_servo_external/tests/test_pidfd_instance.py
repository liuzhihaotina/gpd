"""Local subprocess pidfd observation; no robot, device or process signals."""
import os
import subprocess
import sys
import unittest

from arm_visual_servo_external.remote.pidfd_instance import PinnedProcess, ProcessInstanceHold
from arm_visual_servo_external.runtime.process_identity import inspect_process


@unittest.skipUnless(hasattr(os,'pidfd_open'), 'Linux pidfd unavailable')
class PinnedProcessTests(unittest.TestCase):
    def test_self_pidfd_revalidated_no_io_permission(self):
        expected=inspect_process(os.getpid())
        with PinnedProcess(expected) as pinned:
            result=pinned.require_alive()
            self.assertTrue(result['instance_bound'])
            self.assertFalse(result['execution_allowed'])
            self.assertFalse(result['loaded_module_attested'])
            self.assertFalse(result['device_exclusivity_proven'])
        with self.assertRaisesRegex(ProcessInstanceHold,'pidfd_unavailable_or_inherited'):
            pinned.require_alive()

    def test_child_exit_is_latched_not_followed_by_pid(self):
        child=subprocess.Popen([sys.executable,'-c','import sys;sys.stdin.read()'],
                               stdin=subprocess.PIPE,stdout=subprocess.DEVNULL,
                               stderr=subprocess.DEVNULL)
        try:
            expected=inspect_process(child.pid)
            with PinnedProcess(expected) as pinned:
                child.communicate(timeout=5)
                with self.assertRaises(ProcessInstanceHold):
                    pinned.require_alive()
                with self.assertRaises(ProcessInstanceHold):
                    pinned.require_alive()
        finally:
            if child.poll() is None:
                child.communicate(timeout=5)

    def test_bad_identity_rejected_before_pin(self):
        expected=inspect_process(os.getpid())
        from dataclasses import replace
        with self.assertRaises(ProcessInstanceHold):
            PinnedProcess(replace(expected,start_ticks=expected.start_ticks+1))


if __name__=='__main__':
    unittest.main(verbosity=2)
