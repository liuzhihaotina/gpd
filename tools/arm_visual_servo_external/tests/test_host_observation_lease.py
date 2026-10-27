"""Host observation lease: locked fake-bus ledger + real pidfd, no device."""
import os
from pathlib import Path
import tempfile
import unittest

from arm_visual_servo_external.remote.host_observation import ReadOnlyHostEvidence
from arm_visual_servo_external.remote.host_observation_lease import (
    HostObservationLease, ObservationHold,
)
from arm_visual_servo_external.runtime.session_ledger import SessionLedger


@unittest.skipUnless(hasattr(os, 'pidfd_open'), 'Linux pidfd unavailable')
class HostObservationLeaseTests(unittest.TestCase):
    def test_fake_regular_file_original_bound_no_execution_permission(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            bus=root/'fake-bus.regular-file'
            bus.write_bytes(b'FAKE ONLY\n')
            state=root/'bus-state'
            SessionLedger.provision(state,bus_id='FAKE-BUS')
            fd=os.open(bus,os.O_RDONLY)
            try:
                with SessionLedger(state,bus_id='FAKE-BUS') as ledger:
                    ledger.begin(session_id='S',authorization_id='A')
                    with HostObservationLease(ledger=ledger,session_id='S',
                                              authorization_id='A',device=bus,
                                              test_regular_file=True) as lease:
                        try:
                            result=lease.bind_original(os.getpid())
                        except ObservationHold as exc:
                            # A concurrent unrelated /proc fd race must HOLD.
                            self.assertIn('fd_scan_incomplete',str(exc))
                        else:
                            self.assertTrue(result['pidfd_held'])
                            self.assertFalse(result['quiesce_allowed'])
                            self.assertFalse(result['open_allowed'])
                            self.assertFalse(result['hardware_read_allowed'])
                            self.assertFalse(result['motion_authorized'])
                            self.assertTrue(result['synthetic'])
                            self.assertEqual(lease.revalidate()['status'],'HOLD')
                    ledger.finish(fault='fake_test_completed_no_real_io')
            finally:
                os.close(fd)

    def test_missing_original_fd_latches_and_does_not_retry(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            bus=root/'fake-bus.regular-file'
            bus.write_bytes(b'FAKE ONLY\n')
            state=root/'bus-state'
            SessionLedger.provision(state,bus_id='FAKE-BUS')
            with SessionLedger(state,bus_id='FAKE-BUS') as ledger:
                ledger.begin(session_id='S',authorization_id='A')
                lease=HostObservationLease(ledger=ledger,session_id='S',
                                           authorization_id='A',device=bus,
                                           test_regular_file=True)
                with self.assertRaises(ObservationHold):
                    lease.bind_original(os.getpid())
                self.assertTrue(lease.closed)
                self.assertFalse(lease.report()['open_allowed'])
                with self.assertRaises(ObservationHold):
                    lease.bind_original(os.getpid())
                ledger.finish(fault='fake_missing_owner_no_retry')

    def test_no_active_ledger_refuses_construction(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            state=root/'bus-state'
            SessionLedger.provision(state,bus_id='FAKE-BUS')
            with SessionLedger(state,bus_id='FAKE-BUS') as ledger:
                with self.assertRaises(RuntimeError):
                    HostObservationLease(ledger=ledger,session_id='S',
                                         authorization_id='A',device=root/'fake',
                                         test_regular_file=True)


if __name__=='__main__':
    unittest.main(verbosity=2)
