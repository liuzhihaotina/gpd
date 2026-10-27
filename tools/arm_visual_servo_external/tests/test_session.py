import tempfile
from pathlib import Path
import unittest
from arm_visual_servo_external.protocol.bus_owner import BusOwner
from arm_visual_servo_external.tools.simulation.simulate_session import run_simulation
from test_external import Clock,FakeTransport
from arm_visual_servo_external.runtime.journal import DurableJournal


class SessionTests(unittest.TestCase):
    def test_successful_single_step_is_not_grasp(self):
        with tempfile.TemporaryDirectory() as t:
            result=run_simulation(Path(t)/'ok')
            self.assertTrue(result['assessment']['improved'])
            self.assertFalse(result['automatic_grasp_allowed'])
            self.assertFalse(result['serial_device_opened'])
            self.assertEqual(result['fake_motion_count'],1)
            self.assertTrue(result['journal_inspection']['integrity_valid'])
    def test_fault_scenarios_never_auto_reverse(self):
        with tempfile.TemporaryDirectory() as t:
            for scenario in ('lost_target','worsen','read_timeout'):
                result=run_simulation(Path(t)/scenario,scenario=scenario)
                self.assertEqual(result['fake_motion_count'],1)
                self.assertFalse(result['automatic_grasp_allowed'])
                if scenario=='read_timeout':self.assertEqual(result['status'],'fault_stopped')
                else:
                    self.assertFalse(result['assessment']['improved'])
                    self.assertFalse(result['assessment']['automatic_return_allowed'])
    def test_restart_cannot_replay_existing_path(self):
        with tempfile.TemporaryDirectory() as t:
            p=Path(t)/'session';run_simulation(p)
            with self.assertRaises(FileExistsError):run_simulation(p)
    def test_owner_recreation_cannot_reset_session_budget(self):
        with tempfile.TemporaryDirectory() as t:
            clock=Clock();log=DurableJournal(Path(t)/'session',authorization_id='fake',boot_id='fake',clock=clock)
            try:
                bus=FakeTransport(clock);BusOwner(bus,clock=clock,journal=log)
                with self.assertRaises(RuntimeError):BusOwner(bus,clock=clock,journal=log)
                self.assertEqual(bus.writes,[])
            finally:log.close()


if __name__=='__main__':unittest.main(verbosity=2)
