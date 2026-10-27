"""Durability ordering and failure tests; temporary local files only."""
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from arm_visual_servo_external.protocol.bus_owner import BusOwner
from arm_visual_servo_external.runtime.journal import DurableJournal
from test_external import Clock, FakeTransport


class DurableTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(); self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name)/'session'; self.clock = Clock()
        self.log = DurableJournal(self.path, authorization_id='fake-auth', boot_id='fake-boot', clock=self.clock)
        self.addCleanup(self.log.close)
        self.transport = FakeTransport(self.clock)
        self.owner = BusOwner(self.transport, clock=self.clock, journal=self.log)
    def arm(self, owner=None):
        (owner or self.owner).arm_once(live_enabled=True, runtime_identity_verified=True,
            exclusive_owner_verified=True, publishers_quiesced=True, clearance_verified=True)
    def test_cannot_reopen_running_or_cleanly_closed_session(self):
        for closed in (False,True):
            if closed: self.log.close()
            with self.assertRaises(FileExistsError):
                DurableJournal(self.path,authorization_id='fake-auth',boot_id='fake-boot')
    def test_no_journal_blocks_permission(self):
        owner=BusOwner(self.transport,clock=self.clock);owner.snapshot()
        with self.assertRaises(RuntimeError): self.arm(owner)
        self.assertEqual(self.transport.writes,[])
    def test_intent_fsynced_before_transport_called(self):
        snapshot=self.owner.snapshot();self.arm()
        original=self.transport.write
        def checked(data, deadline):
            inspection=DurableJournal.inspect(self.path)
            self.assertTrue(inspection['integrity_valid'])
            self.assertEqual(inspection['records'][-1]['event'],'motion_intent_durable')
            self.assertEqual(inspection['motion_attempts'],1)
            original(data,deadline)
        self.transport.write=checked
        self.owner.step(snapshot,{6:-1})
        records=DurableJournal.inspect(self.path)['records']
        self.assertEqual(records[-1]['event'],'motion_write_returned')
    def test_intent_disk_failure_prevents_send_and_retry(self):
        snapshot=self.owner.snapshot();self.arm()
        with patch.object(self.log,'append',side_effect=OSError('disk full')):
            with self.assertRaises(OSError): self.owner.step(snapshot,{6:1})
        with self.assertRaises(RuntimeError): self.owner.snapshot()
        self.assertEqual(self.transport.writes,[])
    def test_result_disk_failure_after_write_latches(self):
        snapshot=self.owner.snapshot();self.arm();original=self.log.append
        def append(event,data):
            if event=='motion_write_returned':raise OSError('lost result record')
            return original(event,data)
        with patch.object(self.log,'append',side_effect=append):
            with self.assertRaises(OSError):self.owner.step(snapshot,{6:1})
        self.assertEqual(len(self.transport.writes),1)
        self.assertEqual(DurableJournal.inspect(self.path)['motion_attempts'],1)
        with self.assertRaises(RuntimeError):self.owner.snapshot()
    def test_partial_journal_append_never_writes_serial(self):
        snapshot=self.owner.snapshot();self.arm();original=os.write
        def partial(fd,data):return original(fd,data[:len(data)//2])
        with patch('arm_visual_servo_external.runtime.journal.os.write',side_effect=partial):
            with self.assertRaises(OSError):self.owner.step(snapshot,{6:1})
        self.assertFalse(DurableJournal.inspect(self.path)['integrity_valid'])
        self.assertEqual(self.transport.writes,[])
    def test_slow_storage_invalidates_state_before_send(self):
        snapshot=self.owner.snapshot();self.arm();original=self.log.append
        def slow(event,data):
            value=original(event,data)
            if event=='motion_intent_durable':self.clock.advance(1)
            return value
        with patch.object(self.log,'append',side_effect=slow):
            with self.assertRaises(TimeoutError):self.owner.step(snapshot,{6:1})
        self.assertEqual(self.transport.writes,[])
        self.assertTrue(self.owner.fault)
    def test_tamper_detected_inspection_never_arms(self):
        self.log.append('test',{'v':1});self.log.close()
        p=self.path/'events.jsonl';p.write_bytes(p.read_bytes().replace(b'"v":1',b'"v":2'))
        result=DurableJournal.inspect(self.path)
        self.assertFalse(result['integrity_valid'])
        self.assertFalse(result['execution_resume_allowed'])
    def test_clean_inspection_also_denies_resume(self):
        result=DurableJournal.inspect(self.path)
        self.assertTrue(result['integrity_valid'])
        self.assertFalse(result['execution_resume_allowed'])
    def test_journal_failure_clears_existing_permit(self):
        self.owner.snapshot();self.arm()
        with patch.object(self.log,'append',side_effect=OSError('disk full')):
            with self.assertRaises(OSError): self.arm()
        self.assertIsNone(self.owner._permit)
        self.assertTrue(self.owner.fault)


if __name__=='__main__':unittest.main(verbosity=2)
