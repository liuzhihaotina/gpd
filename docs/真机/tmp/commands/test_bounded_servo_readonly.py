#!/usr/bin/env python3
"""Fake-bus regressions only; never imports robot/ROS/serial libraries."""
import ast
from pathlib import Path
import struct
import threading
import unittest
from bounded_servo_readonly import BoundedServoReader, Packet, POSITION, OFFSET, decode, encode_query


class Clock:
    def __init__(self): self.now = 10.
    def __call__(self): return self.now


class Bus:
    def __init__(self, clock, replies=(), queued=()):
        self.clock = clock
        self.replies = list(replies)
        self.events = list(queued)
        self.requests = []
    def send(self, command, servo_id, deadline):
        self.requests.append((command, servo_id, deadline))
        for delay, raw, stamp_override in self.replies:
            at = self.clock() + delay
            stamp = at if stamp_override is None else stamp_override
            self.events.append((at, Packet(raw, stamp)))
        self.events.sort(key=lambda x:x[0])
    def receive(self, timeout):
        end = self.clock() + timeout
        if self.events and self.events[0][0] <= end:
            at, packet = self.events.pop(0)
            self.clock.now = max(self.clock(), at)
            return packet
        self.clock.now = end
        raise TimeoutError('no bus response')


def pos(sid=6, cmd=POSITION, value=501, success=0):
    return struct.pack('<BBbh', sid, cmd, success, value)


class ReaderTests(unittest.TestCase):
    def make(self, replies=(), queued=(), max_discard=64):
        c = Clock();b = Bus(c, replies, queued);lock = threading.Lock()
        r = BoundedServoReader(b.send,b.receive,lock,clock=c,max_discard=max_discard)
        return c,b,lock,r

    def test_exact_position_reply_and_no_cache_claim(self):
        c,b,lock,r = self.make([(0.01,pos(value=497),None)])
        result=r.read(6,POSITION)
        self.assertEqual(result.status,'matching_reply_received')
        self.assertEqual(result.value,497)
        self.assertTrue(result.wire_id_command_matched)
        self.assertFalse(result.hardware_sample_freshness_proven)
        self.assertFalse(result.target_cache_used)
        self.assertEqual(len(b.requests),1)
        self.assertFalse(lock.locked())
        self.assertFalse(r.session_uncertain)

    def test_offset_read_is_signed_and_not_written(self):
        _,b,_,r=self.make([(.01,struct.pack('<BBbb',2,OFFSET,0,-17),None)])
        result=r.read(2,OFFSET)
        self.assertEqual(result.value,-17)
        self.assertEqual([x[:2] for x in b.requests],[(OFFSET,2)])

    def test_wrong_id_command_length_and_old_stamp_skipped(self):
        replies=[(.01,pos(sid=5),None),(.02,pos(cmd=0x07),None),
                 (.03,b'bad',None),(.04,pos(value=600),9.),(.05,pos(value=498),None)]
        _,b,_,r=self.make(replies)
        result=r.read(6,POSITION)
        self.assertEqual(result.value,498)
        self.assertEqual(result.discarded_packets,4)
        self.assertEqual(len(b.requests),1)

    def test_preexisting_exact_reply_drained_before_send(self):
        queued=[(9.,Packet(pos(value=800),9.))]
        _,_,_,r=self.make([(.01,pos(value=499),None)],queued)
        result=r.read(6,POSITION)
        self.assertEqual(result.value,499)
        self.assertEqual(result.discarded_packets,1)

    def test_no_response_deadline_and_no_automatic_retry(self):
        c,b,lock,r=self.make()
        first=r.read(6,POSITION,timeout_s=.3)
        self.assertEqual(first.status,'timeout_after_send')
        self.assertAlmostEqual(c(),10.3)
        self.assertIsNone(first.value)
        self.assertTrue(r.session_uncertain)
        again=r.read(6,POSITION)
        self.assertEqual(again.status,'session_uncertain_no_send')
        self.assertEqual(len(b.requests),1)
        self.assertFalse(lock.locked())

    def test_late_reply_cannot_be_retried_on_same_reader(self):
        c,b,_,r=self.make([(.5,pos(),None)])
        result=r.read(6,POSITION,timeout_s=.1)
        self.assertIsNone(result.value)
        c.now=10.6
        self.assertEqual(r.read(6,POSITION).status,'session_uncertain_no_send')
        self.assertEqual(len(b.requests),1)

    def test_same_id_late_old_reply_is_unidentifiable_not_marked_fresh(self):
        # Protocol has no transaction number. Model an old in-flight reply
        # arriving after a new query; software cannot distinguish it.
        c,b,_,r=self.make([(.02,pos(value=500),None)])
        result=r.read(6,POSITION)
        self.assertTrue(result.wire_id_command_matched)
        self.assertFalse(result.hardware_sample_freshness_proven)
        self.assertEqual(result.value,500)

    def test_bus_lock_busy_does_not_send(self):
        class Busy:
            def acquire(self,timeout): return False
            def release(self): raise AssertionError('unowned lock release')
        c=Clock();b=Bus(c)
        r=BoundedServoReader(b.send,b.receive,Busy(),clock=c)
        self.assertEqual(r.read(6,POSITION).status,'bus_busy_no_send')
        self.assertEqual(b.requests,[])

    def test_continuously_nonquiet_queue_count_bounded_no_send(self):
        queued=[(9.,Packet(pos(),9.))]*10
        _,b,_,r=self.make(queued=queued,max_discard=3)
        result=r.read(6,POSITION)
        self.assertEqual(result.status,'queue_not_quiet_no_send')
        self.assertEqual(result.discarded_packets,3)
        self.assertEqual(len(b.requests),0)

    def test_after_send_packet_flood_poisoned(self):
        _,b,_,r=self.make([(.01,pos(sid=5),None)]*10,max_discard=3)
        result=r.read(6,POSITION)
        self.assertEqual(result.status,'packet_limit_after_send')
        self.assertTrue(r.session_uncertain)
        self.assertIsNone(result.value)

    def test_device_error_and_implausible_values_never_cache_filled(self):
        for data,status in [(pos(success=-1),'device_error'),(pos(value=1001),'out_of_range'),
                            (pos(value=-1),'out_of_range')]:
            _,_,_,r=self.make([(.01,data,None)])
            result=r.read(6,POSITION)
            self.assertEqual(result.status,status)
            self.assertIsNone(result.value)
            self.assertTrue(r.session_uncertain)
        _,_,_,r=self.make([(.01,struct.pack('<BBbb',6,OFFSET,0,127),None)])
        self.assertEqual(r.read(6,OFFSET).status,'out_of_range')

    def test_send_exception_is_possibly_sent_no_retry(self):
        c,b,lock,r=self.make()
        def broken(*args):raise OSError('write status uncertain')
        r=BoundedServoReader(broken,b.receive,lock,clock=c)
        result=r.read(6,POSITION)
        self.assertEqual(result.status,'transport_error_after_possible_send')
        self.assertIsNone(result.value)
        self.assertTrue(r.session_uncertain)
        self.assertFalse(lock.locked())

    def test_receive_exception_before_send_does_not_poison(self):
        c,b,lock,_=self.make()
        def broken(timeout):raise OSError('queue unavailable')
        r=BoundedServoReader(b.send,broken,lock,clock=c)
        result=r.read(6,POSITION)
        self.assertEqual(result.status,'transport_error_no_send')
        self.assertFalse(r.session_uncertain)
        self.assertEqual(b.requests,[])
        self.assertFalse(lock.locked())

    def test_timeout_includes_send_time(self):
        c,b,lock,_=self.make()
        def slow(command,sid,deadline):
            b.requests.append((command,sid,deadline));c.now=deadline+.01
        r=BoundedServoReader(slow,b.receive,lock,clock=c)
        self.assertEqual(r.read(6,POSITION,timeout_s=.1).status,'timeout_after_send')
        self.assertTrue(r.session_uncertain)

    def test_future_timestamp_not_accepted(self):
        _,_,_,r=self.make([(.01,pos(),99.),(.02,pos(value=496),None)])
        result=r.read(6,POSITION)
        self.assertEqual(result.value,496)
        self.assertEqual(result.discarded_packets,1)

    def test_invalid_requests_never_write_anything(self):
        _,b,_,r=self.make()
        for sid,cmd in [(254,POSITION),(0,POSITION),(7,POSITION),(True,POSITION),
                        (6,0x01),(6,0x0B),(6,0x0C),(6,0x23)]:
            with self.assertRaises(ValueError):r.read(sid,cmd)
        for timeout in (0,-1,float('nan'),float('inf'),True,3,'0.3'):
            with self.assertRaises(ValueError):r.read(6,POSITION,timeout_s=timeout)
        self.assertEqual(b.requests,[])

    def test_query_envelope_crc_matches_sdk_without_importing_driver(self):
        # Parse static literal CRC table, do not import module with serial code.
        path=Path(__file__).resolve().parent.parent/'data/servo_feedback_source_audit_v1/hardware_sdk_runtime.py'
        tree=ast.parse(path.read_text())
        table=next(ast.literal_eval(n.value) for n in tree.body
                   if isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='crc8_table' for t in n.targets))
        for sid in range(1,7):
            for cmd in (POSITION,OFFSET):
                packet=encode_query(sid,cmd)
                self.assertEqual(packet[:6],bytes((0xAA,0x55,5,2,cmd,sid)))
                crc=0
                for byte in packet[2:-1]:crc=table[crc^byte]
                self.assertEqual(packet[-1],crc)
        for cmd in (0x01,0x0B,0x0C,0x23):
            with self.assertRaises(ValueError):encode_query(6,cmd)
        with self.assertRaises(ValueError):encode_query(254,POSITION)

    def test_reflection_of_wrong_format_rejected(self):
        self.assertEqual(decode(bytes([6,POSITION]),6,POSITION),('malformed',None))
        self.assertEqual(decode(pos(sid=254),6,POSITION),('unrelated',None))
        with self.assertRaises(ValueError):decode(b'',6,0x01)


if __name__=='__main__':unittest.main()
