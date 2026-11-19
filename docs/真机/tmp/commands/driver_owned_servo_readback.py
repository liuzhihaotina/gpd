#!/usr/bin/env python3
"""Staged in-driver adapter. Reuses one Board port; never opens a serial port.

Opt-in integration only. Transport failures latch; no automatic recovery or
resend. Regular SDK command bytes are unchanged but writes become bounded.
Read timeout poisons reads, not a proof of an emergency stop capability.
"""
import math
import queue
import threading
import time
from bounded_servo_readonly import BoundedServoReader, Packet, encode_query


class DriverOwnedServoReadback:
    def __init__(self, board, *, clock=time.monotonic):
        self.board = board
        self.clock = clock
        self.queue = queue.Queue(maxsize=64)
        self.write_lock = threading.Lock()
        self.write_fault = False
        self.overflow = False
        self.rx_packets = 0
        # Existing receive timeout is distinct from serial WRITE timeout.
        board.port.write_timeout = .1
        self.reader = BoundedServoReader(self.send_query, self.receive,
                                        board.servo_read_lock, clock=clock)

    def on_payload(self, payload):
        # Called by existing CRC-validated BUS_SERVO parser, never raw serial.
        self.rx_packets += 1
        try:
            self.queue.put_nowait(Packet(bytes(payload), self.clock()))
        except queue.Full:
            self.overflow = True

    def receive(self, timeout):
        if self.overflow:
            raise RuntimeError('receive queue overflow; owner inspection required')
        try:
            return self.queue.get(block=False) if timeout == 0 else self.queue.get(timeout=timeout)
        except queue.Empty as exc:
            raise TimeoutError('no matching bus data yet') from exc

    def write_frame(self, frame, deadline):
        """Single bounded write on existing port; no retries, including partial."""
        if not math.isfinite(deadline):
            raise ValueError('finite deadline required')
        acquired = self.write_lock.acquire(timeout=max(0., deadline-self.clock()))
        if not acquired:
            raise TimeoutError('serial write lock deadline')
        try:
            if self.write_fault:
                raise RuntimeError('serial write session faulted; no further bytes allowed')
            remaining = deadline-self.clock()
            if remaining <= 0:
                raise TimeoutError('write deadline before send')
            self.board.port.write_timeout = min(.1, remaining)
            try:
                count = self.board.port.write(bytes(frame))
                if count != len(frame):
                    raise OSError('partial serial write; never auto-resend')
                if self.clock() > deadline:
                    raise TimeoutError('write exceeded deadline')
            except Exception:
                self.write_fault = True
                raise
        finally:
            self.write_lock.release()

    def send_query(self, command, servo_id, deadline):
        self.write_frame(encode_query(servo_id, command), deadline)

    def read(self, servo_id, command, *, timeout_s=.3):
        return self.reader.read(servo_id, command, timeout_s=timeout_s)
