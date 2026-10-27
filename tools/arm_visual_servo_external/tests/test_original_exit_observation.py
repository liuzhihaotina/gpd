"""Exercise pinned child exit plus fake-bus fd release; never signals robot."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from arm_visual_servo_external.remote.host_observation_lease import (
    HostObservationLease, ObservationHold,
)
from arm_visual_servo_external.runtime.session_ledger import SessionLedger


@unittest.skipUnless(hasattr(os,'pidfd_open'), 'Linux pidfd unavailable')
class OriginalExitObservationTests(unittest.TestCase):
    def test_child_exit_and_fd_release_still_cannot_open_serial(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            bus=root/'fake-bus.regular-file'
            bus.write_bytes(b'FAKE ONLY\n')
            state=root/'bus-state'
            SessionLedger.provision(state,bus_id='FAKE-BUS')
            code=('import os,sys\n'
                  'fd=os.open(sys.argv[1],os.O_RDONLY)\n'
                  'print("READY",flush=True)\n'
                  'sys.stdin.read()\n'
                  'os.close(fd)\n')
            child=subprocess.Popen([sys.executable,'-c',code,str(bus)],
                                   stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                                   stderr=subprocess.PIPE,text=True)
            try:
                self.assertEqual(child.stdout.readline().strip(),'READY')
                with SessionLedger(state,bus_id='FAKE-BUS') as ledger:
                    ledger.begin(session_id='S',authorization_id='A')
                    with HostObservationLease(ledger=ledger,session_id='S',
                                              authorization_id='A',device=bus,
                                              test_regular_file=True) as lease:
                        try:
                            lease.bind_original(child.pid)
                        except ObservationHold as exc:
                            self.assertIn('fd_scan_incomplete',str(exc))
                        else:
                            with self.assertRaisesRegex(ObservationHold,
                                                        'original_process_exit_not_observed'):
                                lease.observe_original_exit_and_fd_release()
                            # Fail-closed lease latches; a new lease is required
                            # only for isolated test evidence, never live retry.
                    ledger.finish(fault='fake_test_no_real_handover')
            finally:
                child.communicate(timeout=5)
            self.assertEqual(bus.read_bytes(),b'FAKE ONLY\n')


if __name__=='__main__':
    unittest.main(verbosity=2)
