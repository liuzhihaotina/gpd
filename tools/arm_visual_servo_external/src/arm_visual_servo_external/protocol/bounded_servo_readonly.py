#!/usr/bin/env python3
"""Offline-tested read-only servo response validator; NOT a deployed driver.

No ROS, serial, SDK or network imports. Integration must supply a single shared
bus lock and deadline-aware transport. Only unicast position/offset queries are
allowed. Never supplies a cached target when hardware data is unavailable.

Wire protocol has no transaction sequence: even an exact ID/command reply can
be an old in-flight reply. Reception after send does not prove sample freshness.
Timeout/failure after sending poisons this reader; no automatic retry/reset.
"""
from __future__ import annotations
from dataclasses import dataclass, asdict
import math
import struct
import threading
import time
from typing import Callable

POSITION = 0x05
OFFSET = 0x22
_FORMAT = {POSITION: '<BBbh', OFFSET: '<BBbb'}
_RANGE = {POSITION: (0, 1000), OFFSET: (-125, 125)}


@dataclass(frozen=True)
class Packet:
    raw: bytes
    received_monotonic: float


@dataclass(frozen=True)
class ReadResult:
    servo_id: int
    command: int
    status: str
    value: int | None = None
    sent_monotonic: float | None = None
    received_monotonic: float | None = None
    discarded_packets: int = 0
    error: str | None = None
    wire_id_command_matched: bool = False
    hardware_sample_freshness_proven: bool = False
    automatic_retry_allowed: bool = False
    target_cache_used: bool = False

    def to_dict(self):
        return asdict(self)


def encode_query(servo_id: int, command: int) -> bytes:
    """SDK controller envelope for whitelisted READ query, including CRC8.

    This function returns bytes only. It never opens/writes a serial port.
    Layout verified against archived Board.buf_write, not physical hardware.
    """
    if type(servo_id) is not int or not 1 <= servo_id <= 6:
        raise ValueError('only unicast arm IDs 1..6 allowed')
    if type(command) is not int or command not in _FORMAT:
        raise ValueError('only position/offset reads allowed')
    body = bytes((5, 2, command, servo_id))
    crc = 0
    for byte in body:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8C if crc & 1 else 0)
    return bytes((0xAA, 0x55)) + body + bytes((crc,))


def decode(raw: bytes, servo_id: int, command: int):
    """Return (classification, value); no implicit broadcast or command aliases."""
    if command not in _FORMAT:
        raise ValueError('only position and offset read commands allowed')
    if not isinstance(raw, bytes) or len(raw) != struct.calcsize(_FORMAT[command]):
        return 'malformed', None
    sid, cmd, success, value = struct.unpack(_FORMAT[command], raw)
    if sid != servo_id or cmd != command:
        return 'unrelated', None
    if success != 0:
        return 'device_error', None
    low, high = _RANGE[command]
    if not low <= value <= high:
        return 'out_of_range', None
    return 'matched', value


class BoundedServoReader:
    """Transport contract (not supplied here):

    send_query(command, servo_id, absolute_monotonic_deadline): sends exactly
      one read request, no writes/stop/torque or automatic retries. Must return
      within deadline, with serial write timeout enforced by bus owner.
    receive(timeout_seconds): returns Packet or raises TimeoutError, including
      nonblocking timeout=0. Packet timestamps originate at actual reception.
    bus_lock: the SAME lock used by every reader of the existing driver bus.

    Constructing this class must not open another serial connection. The queue
    parser must already have checked frame CRC/type. This code checks payload.
    No watchdog can interrupt an arbitrary blocking send/receive callback;
    bounded execution depends on transport honoring the above contract.
    """
    def __init__(self, send_query: Callable, receive: Callable, bus_lock,
                 *, clock=time.monotonic, max_discard=64):
        if type(max_discard) is not int or not 1 <= max_discard <= 1024:
            raise ValueError('invalid packet limit')
        if not callable(send_query) or not callable(receive) or not callable(clock):
            raise ValueError('transport and clock must be callable')
        self._send = send_query
        self._receive = receive
        self._lock = bus_lock
        self._clock = clock
        self._max_discard = max_discard
        self._uncertain = False
        # Prevent simultaneous use of this object even if caller passes a
        # reentrant bus lock. Does not replace shared bus ownership.
        self._request_lock = threading.Lock()

    @property
    def session_uncertain(self):
        return self._uncertain

    def read(self, servo_id: int, command: int, *, timeout_s=.3):
        if type(servo_id) is not int or not 1 <= servo_id <= 6:
            raise ValueError('only unicast arm IDs 1..6 allowed')
        if type(command) is not int or command not in _FORMAT:
            raise ValueError('non-read or unsupported command rejected')
        if (isinstance(timeout_s, bool) or not isinstance(timeout_s, (int, float))
                or not math.isfinite(timeout_s) or not .001 <= timeout_s <= 2):
            raise ValueError('timeout must be finite .001..2 seconds')
        deadline = self._clock() + timeout_s
        sent = None
        dropped = 0
        got_bus = False
        got_request = False

        def result(status, **kw):
            return ReadResult(servo_id, command, status, sent_monotonic=sent,
                              discarded_packets=dropped, **kw)
        try:
            got_request = self._request_lock.acquire(timeout=max(0., deadline-self._clock()))
            if not got_request:
                return result('busy_no_send')
            if self._uncertain:
                return result('session_uncertain_no_send',
                    error='prior request unresolved; bus-owner resynchronization required')
            got_bus = self._lock.acquire(timeout=max(0., deadline-self._clock()))
            if not got_bus:
                return result('bus_busy_no_send')
            # Drain already-received payloads, with both time and count bounds.
            while True:
                if self._clock() >= deadline:
                    return result('deadline_before_send')
                try:
                    self._receive(0.)
                except TimeoutError:
                    break
                dropped += 1
                if dropped >= self._max_discard:
                    return result('queue_not_quiet_no_send')
            if self._clock() >= deadline:
                return result('deadline_before_send')
            # Mark potentially sent BEFORE calling transport: write exception
            # may mean partial or completed transmission; never retry blindly.
            sent = self._clock()
            self._send(command, servo_id, deadline)
            while self._clock() < deadline:
                try:
                    packet = self._receive(max(0., deadline-self._clock()))
                except TimeoutError:
                    break
                if self._clock() > deadline:
                    break
                if (not isinstance(packet, Packet)
                        or not math.isfinite(packet.received_monotonic)
                        or packet.received_monotonic > self._clock()):
                    dropped += 1
                elif packet.received_monotonic <= sent:
                    dropped += 1
                else:
                    status, value = decode(packet.raw, servo_id, command)
                    if status == 'matched':
                        return result('matching_reply_received', value=value,
                            received_monotonic=packet.received_monotonic,
                            wire_id_command_matched=True)
                    if status in ('device_error', 'out_of_range'):
                        self._uncertain = True
                        return result(status, received_monotonic=packet.received_monotonic,
                                      wire_id_command_matched=True)
                    dropped += 1
                if dropped >= self._max_discard:
                    self._uncertain = True
                    return result('packet_limit_after_send')
            self._uncertain = True
            return result('timeout_after_send')
        except Exception as exc:
            if sent is not None:
                self._uncertain = True
            return result('transport_error_after_possible_send' if sent is not None
                          else 'transport_error_no_send', error=f'{type(exc).__name__}: {exc}')
        finally:
            if got_bus:
                self._lock.release()
            if got_request:
                self._request_lock.release()
