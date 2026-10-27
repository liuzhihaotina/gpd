"""Read-only IPC supervision with fake regular-file bus, no SSH or serial."""
import json
import os
from pathlib import Path
import socket
import tempfile
import threading
import unittest

from arm_visual_servo_external.remote.host_observation_lease import HostObservationLease
from arm_visual_servo_external.remote.host_observation_service import (
    ObservationIPCError, ReadOnlyObservationService,
)
from arm_visual_servo_external.runtime.session_ledger import SessionLedger


class ObservationIPCTests(unittest.TestCase):
    def make_case(self, root):
        bus=root/'fake-bus.regular-file'
        bus.write_bytes(b'FAKE ONLY\n')
        state=root/'ledger'
        SessionLedger.provision(state,bus_id='FAKE-BUS')
        return bus,state

    def request(self,path,action,**fields):
        with socket.socket(socket.AF_UNIX,socket.SOCK_STREAM) as client:
            client.settimeout(2)
            client.connect(str(path))
            request={'action':action,'session_id':'FAKE-S',
                     'authorization_id':'FAKE-A',**fields}
            client.sendall((json.dumps(request)+'\n').encode())
            with client.makefile('rb') as stream:
                return json.loads(stream.readline(4097))

    def test_status_and_shutdown_keep_ledger_locked_without_open_permit(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            bus,state=self.make_case(root)
            with SessionLedger(state,bus_id='FAKE-BUS') as ledger:
                ledger.begin(session_id='FAKE-S',authorization_id='FAKE-A')
                with HostObservationLease(ledger=ledger,session_id='FAKE-S',
                                          authorization_id='FAKE-A',device=bus,
                                          test_regular_file=True) as lease:
                    service=ReadOnlyObservationService(lease=lease,socket_path=root/'observe.sock')
                    ready=threading.Event()
                    worker=threading.Thread(target=service.serve,kwargs={'ready':ready})
                    worker.start()
                    try:
                        self.assertTrue(ready.wait(2))
                        for action in ('status','shutdown'):
                            result=self.request(root/'observe.sock',action)
                            self.assertEqual(result['status'],'HOLD')
                            self.assertFalse(result['open_allowed'])
                            self.assertFalse(result['static_read_allowed'])
                            self.assertTrue(result['synthetic'])
                            self.assertEqual(result['action'],action)
                        worker.join(timeout=2)
                        self.assertFalse(worker.is_alive())
                        self.assertFalse((root/'observe.sock').exists())
                        self.assertTrue(lease.closed)
                        self.assertEqual(ledger.active_evidence(session_id='FAKE-S',
                            authorization_id='FAKE-A')['active'],'FAKE-S')
                    finally:
                        if worker.is_alive():
                            self.request(root/'observe.sock','shutdown')
                            worker.join(timeout=2)
                    ledger.finish(fault='fake_observation_only')
            with SessionLedger(state,bus_id='FAKE-BUS') as again:
                with self.assertRaisesRegex(RuntimeError,'persistent HOLD'):
                    again.begin(session_id='FAKE-S2',authorization_id='FAKE-A2')

    def test_forbidden_control_action_is_terminal(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            bus,state=self.make_case(root)
            with SessionLedger(state,bus_id='FAKE-BUS') as ledger:
                ledger.begin(session_id='FAKE-S',authorization_id='FAKE-A')
                lease=HostObservationLease(ledger=ledger,session_id='FAKE-S',
                                           authorization_id='FAKE-A',device=bus,
                                           test_regular_file=True)
                service=ReadOnlyObservationService(lease=lease,socket_path=root/'observe.sock')
                ready=threading.Event()
                worker=threading.Thread(target=service.serve,kwargs={'ready':ready})
                worker.start()
                try:
                    self.assertTrue(ready.wait(2))
                    result=self.request(root/'observe.sock','open')
                    self.assertEqual(result['status'],'HOLD')
                    self.assertIn('observation_action_forbidden',result['fault'])
                    self.assertFalse(result['open_allowed'])
                    worker.join(timeout=2)
                    self.assertFalse(worker.is_alive())
                    self.assertIsNotNone(lease.fault)
                finally:
                    if worker.is_alive():
                        self.request(root/'observe.sock','shutdown')
                        worker.join(timeout=2)
                ledger.finish(fault='fake_forbidden_control_action')

    def test_inactivity_timeout_closes_borrowed_lease(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            bus,state=self.make_case(root)
            with SessionLedger(state,bus_id='FAKE-BUS') as ledger:
                ledger.begin(session_id='FAKE-S',authorization_id='FAKE-A')
                lease=HostObservationLease(ledger=ledger,session_id='FAKE-S',
                                           authorization_id='FAKE-A',device=bus,
                                           test_regular_file=True)
                service=ReadOnlyObservationService(lease=lease,
                    socket_path=root/'observe.sock',lifetime_s=.1)
                ready=threading.Event()
                worker=threading.Thread(target=service.serve,kwargs={'ready':ready})
                worker.start()
                self.assertTrue(ready.wait(2))
                worker.join(timeout=2)
                self.assertFalse(worker.is_alive())
                self.assertEqual(lease.fault,'observation_ipc_lifetime_expired')
                self.assertTrue(lease.closed)
                self.assertFalse((root/'observe.sock').exists())
                ledger.finish(fault='fake_inactivity_timeout')

    def test_real_device_lease_is_not_accepted_even_with_caller_claims(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            bus,state=self.make_case(root)
            with SessionLedger(state,bus_id='FAKE-BUS') as ledger:
                ledger.begin(session_id='FAKE-S',authorization_id='FAKE-A')
                with HostObservationLease(ledger=ledger,session_id='FAKE-S',
                                          authorization_id='FAKE-A') as lease:
                    with self.assertRaisesRegex(ObservationIPCError,
                                                'synthetic_regular_file_lease_required'):
                        ReadOnlyObservationService(lease=lease,
                                                   socket_path=root/'observe.sock')
                ledger.finish(fault='fake_real_device_lease_denied')

    def test_no_arbitrary_paths_peers_or_preexisting_socket(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            bus,state=self.make_case(root)
            with SessionLedger(state,bus_id='FAKE-BUS') as ledger:
                ledger.begin(session_id='FAKE-S',authorization_id='FAKE-A')
                with HostObservationLease(ledger=ledger,session_id='FAKE-S',
                                          authorization_id='FAKE-A',device=bus,
                                          test_regular_file=True) as lease:
                    with self.assertRaisesRegex(ObservationIPCError,'same_euid_peer_required'):
                        ReadOnlyObservationService(lease=lease,socket_path=root/'sock',
                                                   peer_uid=os.geteuid()+1)
                    service=ReadOnlyObservationService(lease=lease,socket_path=root/'sock')
                    with self.assertRaisesRegex(ObservationIPCError,'fixed_observation_request_required'):
                        service.handle({'action':'bind_original','pid':os.getpid(),
                                        'session_id':'FAKE-S','authorization_id':'FAKE-A'})
                    other=root/'do-not-unlink'
                    other.write_text('preserve')
                    other_path=root/'sock'
                    other_path.symlink_to(other)
                    with self.assertRaisesRegex(ObservationIPCError,'existing_socket_never_unlinked'):
                        service.serve()
                    self.assertTrue(other_path.is_symlink())
                    self.assertEqual(other.read_text(),'preserve')
                ledger.finish(fault='fake_no_control_permission')


if __name__=='__main__':unittest.main(verbosity=2)
