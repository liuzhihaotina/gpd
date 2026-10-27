import tempfile
from pathlib import Path
import unittest

from arm_visual_servo_external.remote.owner_socket_rpc import OwnerRPCError, call_owner
from arm_visual_servo_external.remote.remote_control_helper import (
    DEVICE, PROTOCOL, Phase, StateStore, StaticControlHelper,
)
from arm_visual_servo_external.tools.fake.fake_remote_control_chain import (
    FakeHostOps, FakeSocketOwner, run_fake_chain,
)
from arm_visual_servo_external.tools.fake.run_fake_remote_control_acceptance import run


class FakeRemoteControlChainTests(unittest.TestCase):
    def test_six_reads_owner_exits_and_provenance_stays_synthetic(self):
        with tempfile.TemporaryDirectory() as directory:
            row=run_fake_chain(Path(directory)/'session')
        self.assertEqual(row['status'],'FAKE_REMOTE_STATIC_CHAIN_PASSED')
        self.assertEqual(row['queries'],[6,5,4,3,2,1])
        self.assertEqual(row['control_phase'],Phase.CLOSED.value)
        self.assertEqual(row['read_index'],6)
        self.assertIsNone(row['pending_read_id'])
        self.assertTrue(row['close_verified'])
        self.assertTrue(row['owner_exited'])
        self.assertTrue(row['coordinator']['synthetic'])
        self.assertFalse(row['physical_serial_opened'])
        self.assertFalse(row['motion_sent'])
        self.assertEqual(row['fake_ssh_commands'],14)
        self.assertFalse(row['ssh_executable_launched'])

    def test_acceptance_artifact_with_long_destination_uses_short_fake_socket(self):
        with tempfile.TemporaryDirectory() as directory:
            destination=Path(directory)/('long-evidence-directory-'*4)
            result=run(destination)
            self.assertTrue(result['accepted_fake_only'])
            self.assertEqual(result['scenarios']['close_evidence_gap']['queries'],
                             [6,5,4,3,2,1])
            self.assertEqual(result['scenarios']['close_evidence_gap']['fault'],
                             'external_close_unverified')
            self.assertFalse(result['real_hardware_acceptance'])
            self.assertTrue((destination/'result.json').is_file())

    def test_first_read_fault_no_next_axis_close_attempted(self):
        with tempfile.TemporaryDirectory() as directory:
            row=run_fake_chain(Path(directory)/'session',fail_id=6)
        self.assertEqual(row['status'],'HOLD')
        self.assertEqual(row['queries'],[6])
        self.assertEqual(row['control_phase'],Phase.HOLD.value)
        self.assertEqual(row['read_index'],0)
        self.assertEqual(row['pending_read_id'],6)
        self.assertTrue(row['close_verified'])
        self.assertTrue(row['fake_owner_physically_closed'])
        self.assertTrue(row['owner_exited'])
        self.assertEqual(row['fake_ssh_commands'],9)
        self.assertFalse(row['ssh_executable_launched'])

    def test_fd_gap_prevents_open_and_queries(self):
        with tempfile.TemporaryDirectory() as directory:
            row=run_fake_chain(Path(directory)/'session',scan_gap=True)
        self.assertEqual(row['status'],'HOLD')
        self.assertEqual(row['queries'],[])
        self.assertFalse(row['close_verified'])
        self.assertFalse(any(c=='open_owner_once' for c in row['control_actions']))
        self.assertEqual(row['fake_ssh_commands'],4)

    def test_close_evidence_gap_holds_even_after_all_six_queries(self):
        with tempfile.TemporaryDirectory() as directory:
            row=run_fake_chain(Path(directory)/'session',close_gap=True)
        self.assertEqual(row['status'],'HOLD')
        self.assertEqual(row['queries'],[6,5,4,3,2,1])
        self.assertEqual(row['control_phase'],Phase.HOLD.value)
        self.assertFalse(row['close_verified'])
        self.assertTrue(row['fake_owner_physically_closed'])
        self.assertFalse(row['coordinator']['close_verified'])
        self.assertTrue(row['owner_exited'])
        self.assertEqual(row['fault'],'external_close_unverified')

    def test_replay_and_unexpected_action_latch_without_socket_read(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            owner=FakeSocketOwner(root)
            host=FakeHostOps(owner)
            helper=StaticControlHelper(host,store=StateStore(root/'state'),synthetic=True)
            base={'protocol':PROTOCOL,'authorization_id':'FAKE-AUTH',
                  'session_id':'FAKE-SESSION','device_path':DEVICE,
                  'mode':'static_read_only'}
            start=helper.handle({**base,'action':'verify_target',
                                 'config_path':'/ws/docs/真机/tmp/commands/command_config.py'})
            self.assertTrue(start['ok'])
            bad=helper.handle({**base,'action':'shell','command':'echo hello'})
            self.assertFalse(bad['ok'])
            with helper.store.locked():
                self.assertEqual(helper.store.load().phase,Phase.HOLD.value)
            again=helper.handle({**base,'action':'verify_target',
                                  'config_path':'/ws/docs/真机/tmp/commands/command_config.py'})
            self.assertFalse(again['ok'])
            self.assertEqual(host.calls,['verify_target'])

    def test_same_auth_and_session_cannot_repeat_verify_target(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            owner=FakeSocketOwner(root)
            host=FakeHostOps(owner)
            helper=StaticControlHelper(host,store=StateStore(root/'state'),synthetic=True)
            request={'protocol':PROTOCOL,'authorization_id':'FAKE-AUTH',
                     'session_id':'FAKE-SESSION','device_path':DEVICE,
                     'mode':'static_read_only','action':'verify_target',
                     'config_path':'/ws/docs/真机/tmp/commands/command_config.py'}
            self.assertTrue(helper.handle(request)['ok'])
            self.assertFalse(helper.handle(request)['ok'])
            self.assertEqual(host.calls,['verify_target'])
            with helper.store.locked():
                self.assertEqual(helper.store.load().phase,Phase.HOLD.value)

    def test_helper_rejects_claimed_live_host_ops_before_state_or_side_effect(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            owner=FakeSocketOwner(root)
            store=StateStore(root/'state')
            class ClaimedHost(FakeHostOps):
                synthetic=False
            claimed=ClaimedHost(owner)
            with self.assertRaisesRegex(Exception,'authenticated_live_host_ops_not_implemented'):
                StaticControlHelper(claimed,store=store,synthetic=False)
            with self.assertRaisesRegex(Exception,'authenticated_live_host_ops_not_implemented'):
                StaticControlHelper(FakeHostOps(owner),store=store,synthetic=False)
            with self.assertRaisesRegex(Exception,'authenticated_live_host_ops_not_implemented'):
                StaticControlHelper(claimed,store=store,synthetic=True)
            self.assertEqual(claimed.calls,[])
            self.assertFalse(store.started_path.exists())

    def test_owner_socket_forbids_non_rpc_actions(self):
        with self.assertRaisesRegex(OwnerRPCError,'forbidden'):
            call_owner({'action':'move','id':6})


if __name__=='__main__':unittest.main(verbosity=2)
