import tempfile
from pathlib import Path
import unittest
from arm_visual_servo_external.tools.fake.run_static_owner_fake_acceptance import run
from arm_visual_servo_external.protocol.bounded_servo_readonly import encode_query, POSITION

class StaticOwnerFakeAcceptanceTests(unittest.TestCase):
    def test_archived_sdk_six_axis_query_and_shutdown_end_to_end(self):
        with tempfile.TemporaryDirectory() as tmp:
            result=run(Path(tmp)/'session')
        self.assertEqual(result['status'],'FAKE_STATIC_READ_PASSED')
        self.assertEqual(result['wire_frames_hex'],[encode_query(i,POSITION).hex() for i in (6,5,4,3,2,1)])
        self.assertTrue(result['receiver_thread_exited']);self.assertTrue(result['fake_port_closed'])
        self.assertFalse(result['real_hardware_acceptance']);self.assertFalse(result['motion_sent'])
        self.assertFalse(result['offset_commands_sent']);self.assertFalse(result['hardware_sample_freshness_proven'])

if __name__=='__main__':unittest.main(verbosity=2)
