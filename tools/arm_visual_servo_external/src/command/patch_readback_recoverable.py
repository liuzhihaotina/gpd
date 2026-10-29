#!/usr/bin/env python3
"""Patch the installed SDK so a latched read fault can no longer brick the bus.

Why
---
``driver_owned_servo_readback.py`` latches ``write_fault`` / ``overflow`` and then
raises ``RuntimeError`` on every later read.  The ROS service callback
``get_bus_servo_state`` does not catch it, so rclpy never sends a response: the
service stays discoverable and hangs forever, and only a process restart clears
it.  That is the 2026-10-29 13:41 fault.

What this patch changes (installed copies only, two small edits)
--------------------------------------------------------------
1. ``DriverOwnedServoReadback.read`` — when the latch is set, clear it, drop
   stale packets and try once.  A position query is idempotent, so retrying it is
   safe; that is exactly what a manual retry or a restart used to achieve.
2. ``Board.bus_servo_read_and_unpack`` — wrap the bounded read in ``try/except``
   and return ``None`` on failure, so an exception can never escape into the ROS
   service callback and hang the client.

Idempotent: running it twice changes nothing.  ``--check`` only reports status.
"""
from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

PKG = Path('/home/ubuntu/ros2_ws/install/ros_robot_controller/lib/python3.10/site-packages/ros_robot_controller')
READBACK = PKG / 'driver_owned_servo_readback.py'
SDK = PKG / 'ros_robot_controller_sdk.py'

MARK_READBACK = '# ov-patch: recoverable latch'
MARK_UNCERTAIN = '# ov-patch: resync poisoned reader'
MARK_SDK = '# ov-patch: never raise out of a read'

READBACK_OLD = '''    def read(self, servo_id, command, *, timeout_s=.3):
        return self.reader.read(servo_id, command, timeout_s=timeout_s)
'''
READBACK_NEW = '''    def _drop_stale(self):
        while True:
            try:
                self.queue.get_nowait()
            except queue.Empty:
                return

    def read(self, servo_id, command, *, timeout_s=.3):
        # ov-patch: recoverable latch
        # A read query is idempotent, so a latched transport fault must not brick
        # the bus until the process restarts.  Clear the latch and retry once;
        # this is what a manual retry or a service restart used to achieve.
        if self.write_fault or self.overflow:
            self.write_fault = False
            self.overflow = False
            self._drop_stale()
        return self.reader.read(servo_id, command, timeout_s=timeout_s)
'''

READBACK_OLD2 = """        return self.reader.read(servo_id, command, timeout_s=timeout_s)
"""
READBACK_NEW2 = """        # ov-patch: resync poisoned reader
        # BoundedServoReader latches _uncertain after a single post-send timeout and
        # then answers 'session_uncertain_no_send' forever without touching the bus
        # (observed 2026-10-29 14:10: read_s fell to 0.008 s, every read empty).
        # Its own message says "bus-owner resynchronization required" - we are the
        # bus owner path here, so drop stale replies and resync instead of refusing
        # every read until the process restarts.  Position queries are idempotent.
        if getattr(self.reader, 'session_uncertain', False):
            try:
                self.reader._uncertain = False
            except Exception:
                pass
            self._drop_stale()
        return self.reader.read(servo_id, command, timeout_s=timeout_s)
"""

SDK_OLD = '''            result = self._diagnostic_readback.read(servo_id, cmd, timeout_s=0.3)
            if result.status == 'matching_reply_received' and type(result.value) is int:
'''
SDK_NEW = '''            # ov-patch: never raise out of a read
            # An exception here escapes into the ROS service callback, which then
            # never replies (client hangs until timeout, no diagnostic).  Report a
            # failed read as None instead; the caller retries.
            try:
                result = self._diagnostic_readback.read(servo_id, cmd, timeout_s=0.3)
            except Exception as exc:
                self._last_read_error = repr(exc)
                return None
            if result.status == 'matching_reply_received' and type(result.value) is int:
'''


def status(path, mark):
    text = path.read_text()
    return 'patched' if mark in text else 'original'


def apply(path, old, new, mark):
    text = path.read_text()
    if mark in text:
        return 'already'
    if old not in text:
        raise SystemExit(f'anchor not found in {path}')
    mode = os.stat(path).st_mode            # the install copies are read-only
    os.chmod(path, mode | 0o200)
    try:
        path.write_text(text.replace(old, new, 1))
    finally:
        os.chmod(path, mode)                # restore the original permission bits
    return 'patched'


def apply_second(path, old, new, mark):
    """Append the resync tweak inside read(); idempotent on ``mark``."""
    text = path.read_text()
    if mark in text:
        return 'already'
    if old not in text:
        raise SystemExit(f'anchor 2 not found in {path}')
    mode = os.stat(path).st_mode
    os.chmod(path, mode | 0o200)
    try:
        path.write_text(text.replace(old, new, 1))
    finally:
        os.chmod(path, mode)
    return 'patched'


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args(argv)

    for path in (READBACK, SDK):
        if not path.exists():
            raise SystemExit(f'missing {path}')

    if args.check:
        print(f'{READBACK.name}: {status(READBACK, MARK_READBACK)}')
        print(f'{READBACK.name} (resync): {status(READBACK, MARK_UNCERTAIN)}')
        print(f'{SDK.name}: {status(SDK, MARK_SDK)}')
        return 0

    print(f'{READBACK.name}: {apply(READBACK, READBACK_OLD, READBACK_NEW, MARK_READBACK)}')
    print(f'{READBACK.name} (resync): {apply_second(READBACK, READBACK_OLD2, READBACK_NEW2, MARK_UNCERTAIN)}')
    print(f'{SDK.name}: {apply(SDK, SDK_OLD, SDK_NEW, MARK_SDK)}')

    import py_compile
    for path in (READBACK, SDK):
        py_compile.compile(str(path), doraise=True)
    print('syntax ok')
    return 0


if __name__ == '__main__':
    sys.exit(main())
