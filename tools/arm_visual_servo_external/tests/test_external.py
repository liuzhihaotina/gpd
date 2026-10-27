import math
import struct
import threading
import unittest
import tempfile
from pathlib import Path
from arm_visual_servo_external.runtime.journal import DurableJournal
from dataclasses import replace
import numpy as np
from arm_visual_servo_external.protocol.bounded_servo_readonly import Packet, decode, POSITION
from arm_visual_servo_external.protocol.bus_owner import BusOwner, frame, movement_frame
from arm_visual_servo_external.protocol.sdk_overlay import OwnedTransport, make_overlay_class
from arm_visual_servo_external.vision.visual_gate import Observation, ImageStepGate


class Clock:
    def __init__(self): self.t = 100.
    def __call__(self): return self.t
    def advance(self, seconds): self.t += seconds


class FakeTransport:
    def __init__(self, clock):
        self.clock = clock
        self.values = {i: 500 for i in range(1, 7)}
        self.reply = None
        self.queries = []
        self.writes = []
        self.drop = False
        self.wrong = False
        self.write_error = False
    def send_query(self, command, sid, deadline):
        self.queries.append(sid)
        if not self.drop:
            self.clock.advance(.005)
            self.reply = Packet(struct.pack('<BBbh', 9 if self.wrong else sid,
                                           command, 0, self.values[sid]), self.clock())
    def receive(self, timeout):
        if self.reply:
            r, self.reply = self.reply, None
            return r
        self.clock.advance(timeout)
        raise TimeoutError()
    def write(self, data, deadline):
        self.writes.append(data)
        if self.write_error: raise TimeoutError('possible partial send')
        # This fake applies the encoded command; no actual devices.
        payload = data[4:-1]
        for k in range(payload[3]):
            sid, value = struct.unpack_from('<BH', payload, 4+3*k)
            self.values[sid] = value


class OwnerTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock(); self.transport = FakeTransport(self.clock)
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.journal = DurableJournal(Path(self.temp.name)/'session',
            authorization_id='test-only', boot_id='fake', clock=self.clock)
        self.addCleanup(self.journal.close)
        self.owner = BusOwner(self.transport, clock=self.clock, journal=self.journal)
    def arm(self):
        self.owner.arm_once(live_enabled=True, runtime_identity_verified=True,
            exclusive_owner_verified=True, publishers_quiesced=True, clearance_verified=True)
    def test_six_ordered_measured_samples(self):
        s = self.owner.snapshot()
        self.assertEqual(self.transport.queries, [6,5,4,3,2,1])
        self.assertEqual(s.values(), {i:500 for i in range(1,7)})
        self.assertTrue(all(not a.hardware_sample_freshness_proven for a in s.samples))
        self.assertEqual(self.transport.writes, [])
    def test_read_failure_latches_no_retry(self):
        self.transport.drop = True
        with self.assertRaises(RuntimeError): self.owner.snapshot()
        with self.assertRaises(RuntimeError): self.owner.snapshot()
        self.assertEqual(self.transport.queries, [6])
    def test_wrong_id_latches(self):
        self.transport.wrong = True
        with self.assertRaises(RuntimeError): self.owner.snapshot()
        self.assertTrue(self.owner.fault)
    def test_motion_default_disabled(self):
        s = self.owner.snapshot()
        with self.assertRaises(ValueError): self.owner.step(s, {6:-1})
        self.assertEqual(self.transport.writes, [])
    def test_preflight_required(self):
        self.owner.snapshot()
        with self.assertRaises(ValueError):
            self.owner.arm_once(live_enabled=False, runtime_identity_verified=True,
                exclusive_owner_verified=True, publishers_quiesced=True, clearance_verified=True)
    def test_step_is_relative_to_real_value_not_target_cache(self):
        self.transport.values[6] = 612
        s = self.owner.snapshot(); self.arm()
        r = self.owner.step(s, {6:-2})
        self.assertEqual(r['targets'], {6:610})
        self.assertFalse(r['physical_arrival_verified'])
        self.assertEqual(len(self.transport.writes), 1)
    def test_wrist_gripper_and_large_step_rejected(self):
        for delta in ({1:1}, {2:1}, {6:4}, {6:0}, {True:1}):
            s = self.owner.snapshot(); self.arm()
            with self.assertRaises(ValueError): self.owner.step(s, delta)
        self.assertEqual(self.transport.writes, [])
    def test_stale_and_forged_state_rejected(self):
        s = self.owner.snapshot()
        with self.assertRaises(ValueError): self.owner.step(replace(s), {6:1})
        self.clock.advance(1)
        with self.assertRaises(ValueError): self.arm()
    def test_partial_send_latches_no_retry(self):
        s = self.owner.snapshot(); self.arm(); self.transport.write_error = True
        with self.assertRaises(TimeoutError): self.owner.step(s, {6:1})
        with self.assertRaises(RuntimeError): self.owner.step(s, {6:1})
        self.assertEqual(len(self.transport.writes), 1)
    def test_post_motion_measurement_before_next_step(self):
        s = self.owner.snapshot(); self.arm(); self.owner.step(s, {6:1})
        s2 = self.owner.snapshot()
        with self.assertRaises(ValueError): self.arm()
        self.clock.advance(2)
        a = self.owner.snapshot(); self.clock.advance(.15); b = self.owner.snapshot()
        result = self.owner.confirm_arrival([a,b]); self.assertTrue(result['internal_target_reached'])
        self.arm(); self.owner.step(b, {6:-1})
        self.assertEqual(len(self.transport.writes), 2)
    def test_arrival_error_latches(self):
        s = self.owner.snapshot(); self.arm(); self.owner.step(s,{6:3})
        self.transport.values[6] = 490; self.clock.advance(2)
        a = self.owner.snapshot(); self.clock.advance(.15); b = self.owner.snapshot()
        with self.assertRaises(RuntimeError): self.owner.confirm_arrival([a,b])
    def test_cumulative_budget(self):
        self.owner.max_cumulative = 1
        s = self.owner.snapshot(); self.arm()
        with self.assertRaises(ValueError): self.owner.step(s, {6:2})
    def test_expired_session(self):
        self.clock.advance(61)
        with self.assertRaises(RuntimeError): self.owner.snapshot()
        self.assertEqual(self.transport.queries, [])
    def test_operation_lock_blocks_other_writer(self):
        self.owner.operation_lock.acquire()
        try:
            with self.assertRaises(RuntimeError): self.owner.snapshot()
        finally: self.owner.operation_lock.release()
        self.assertEqual(self.transport.queries, [])
    def test_protocol_and_forbidden_commands(self):
        p = movement_frame({6:501},2.)
        self.assertEqual(p[:4], bytes([0xaa,0x55,5,7]))
        self.assertEqual(p[4:8], struct.pack('<BHB',1,2000,1))
        for targets in ({}, {1:550}, {2:500}, {6:1001}):
            with self.assertRaises(ValueError): movement_frame(targets,2.)
        for t in (float('nan'),.1,9,True):
            with self.assertRaises(ValueError): movement_frame({6:501},t)


class FakePort:
    def __init__(self): self.writes = []; self.partial = False
    def write(self, data):
        self.writes.append(data)
        return len(data)-1 if self.partial else len(data)


class FakeBoard:
    def __init__(self):
        self.enable_recv = False
        self.port = FakePort()
        self.parsers = {5:self.packet_report_serial_servo}
    def packet_report_serial_servo(self, data): pass
    def buf_write(self, *args): return 'original'
    def bus_servo_read_and_unpack(self, *args): return 'original'


class OverlayTests(unittest.TestCase):
    def test_original_class_untouched_and_parser_routes(self):
        cls = make_overlay_class(FakeBoard); b = cls()
        self.assertEqual(FakeBoard().buf_write(), 'original')
        b.parsers[5](b'payload')
        self.assertEqual(b.external_transport.receive(0).raw, b'payload')
        with self.assertRaises(RuntimeError): b.buf_write(5,b'x')
        with self.assertRaises(RuntimeError): b.bus_servo_read_and_unpack()
        self.assertEqual(b.port.writes, [])
    def test_partial_transport_write_latches(self):
        c=Clock(); b=FakeBoard(); t=OwnedTransport(b,clock=c); b.port.partial=True
        with self.assertRaises(OSError): t.write(b'abc',c()+.1)
        with self.assertRaises(RuntimeError): t.write(b'abc',c()+.1)
        self.assertEqual(len(b.port.writes),1)
    def test_overflow_latches(self):
        t=OwnedTransport(FakeBoard())
        for _ in range(65): t.on_payload(b'x')
        with self.assertRaises(RuntimeError): t.receive(0)


class VisualTests(unittest.TestCase):
    def setUp(self):
        self.clock=Clock(); self.gate=ImageStepGate(clock=self.clock)
        self.obs=Observation(self.clock(),(10.,-8.),'ref',True,True,.99)
    def test_invalid_visual_limits(self):
        for options in ({'max_step':0},{'max_steps':100},{'max_age':float('nan')}):
            with self.assertRaises(ValueError):ImageStepGate(clock=self.clock,**options)
    def test_future_or_nonfinite_command_time_holds(self):
        for stamp in (float('nan'),self.clock()+5):
            gate=ImageStepGate(clock=self.clock)
            with self.assertRaises(ValueError):gate.assess(self.obs,self.obs,sent_monotonic=stamp)
            self.assertTrue(gate.hold_reason)
    def test_bounded_reducing_proposal(self):
        r=self.gate.propose(self.obs,[[2.,0],[0,2.]],[6,5],model_reference_id='ref')
        self.assertTrue(all(abs(v)<=2 for v in r['deltas'].values()))
        self.assertFalse(r['execution_allowed']); self.assertFalse(r['close_allowed'])
    def test_missing_reference_or_stale_hold(self):
        for bad in (replace(self.obs,grasp_reference_valid=False),replace(self.obs,stamp=0),replace(self.obs,target_visible=False)):
            gate=ImageStepGate(clock=self.clock)
            with self.assertRaises(ValueError): gate.propose(bad,np.eye(2),[6,5],model_reference_id='ref')
            self.assertTrue(gate.hold_reason)
    def test_degenerate_jacobian(self):
        with self.assertRaises(ValueError): self.gate.propose(self.obs,[[1,0],[0,0]],[6,5],model_reference_id='ref')
    def test_wrong_reference(self):
        with self.assertRaises(ValueError): self.gate.propose(self.obs,np.eye(2),[6,5],model_reference_id='other')
    def test_lost_target_no_auto_return(self):
        self.clock.advance(.1)
        with self.assertRaises(ValueError): self.gate.assess(self.obs,replace(self.obs,stamp=self.clock(),target_visible=False),sent_monotonic=100.01)
    def test_nonimproving_and_old_image_hold(self):
        self.clock.advance(.1)
        r=self.gate.assess(self.obs,replace(self.obs,stamp=self.clock(),error_xy_px=(11.,9.)),sent_monotonic=100.01)
        self.assertFalse(r['improved']); self.assertFalse(r['automatic_return_allowed'])
        gate=ImageStepGate(clock=self.clock)
        r=gate.assess(self.obs,self.obs,sent_monotonic=100.01)
        self.assertEqual(r['hold_reason'],'old_image_or_reference_changed')
    def test_improved_is_not_grasp_ready(self):
        self.clock.advance(.1)
        r=self.gate.assess(self.obs,replace(self.obs,stamp=self.clock(),error_xy_px=(1.,1.)),sent_monotonic=100.01)
        self.assertTrue(r['improved']); self.assertFalse(r['grasp_ready'])


if __name__ == '__main__': unittest.main(verbosity=2)
