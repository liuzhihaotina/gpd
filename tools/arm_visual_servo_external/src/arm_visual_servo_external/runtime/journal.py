"""Single-use durable session journal; no device/ROS/process operations.

A session path is exclusive and never resumed for execution, even after clean
close. Reopening is inspection only. New sessions require new authorization;
this module cannot prove authorization or global device exclusivity.
"""
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import threading
import time


class DurableJournal:
    def __init__(self, directory, *, authorization_id, boot_id, clock=time.monotonic):
        if not isinstance(authorization_id, str) or not authorization_id.strip():
            raise ValueError('explicit authorization identifier required')
        if not isinstance(boot_id, str) or not boot_id.strip():
            raise ValueError('boot identity required')
        self.root = Path(directory)
        # Atomic mkdir is also a permanent one-shot marker. Never reuse directory.
        self.root.mkdir(mode=0o700, exist_ok=False)
        self.fd = None
        self.lock = threading.Lock()
        self._claim_lock = threading.Lock()
        self._owner_claimed = False
        self.clock = clock
        self.failed = False
        self.closed = False
        self.sequence = 0
        self.previous = '0' * 64
        try:
            self.fd = os.open(self.root/'events.jsonl', os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self._sync_dir(self.root.parent)
            self._sync_dir(self.root)
            self.append('session_created', {'authorization_id': authorization_id,
                        'boot_id': boot_id, 'execution_resume_allowed': False})
        except BaseException:
            self.failed = True
            if self.fd is not None:
                os.close(self.fd)
                self.fd = None
            raise

    @staticmethod
    def _sync_dir(path):
        fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)

    def append(self, event, data):
        with self.lock:
            if self.failed or self.closed or self.fd is None:
                raise RuntimeError('journal unavailable; execution forbidden')
            try:
                stamp = self.clock()
                if not math.isfinite(stamp):
                    raise ValueError('nonfinite monotonic timestamp')
                row = {'sequence': self.sequence, 'previous_sha256': self.previous,
                       'monotonic': stamp, 'event': event, 'data': data}
                raw = json.dumps(row, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()
                digest = hashlib.sha256(raw).hexdigest()
                line = json.dumps({'record': row, 'sha256': digest}, sort_keys=True,
                                  separators=(',', ':'), allow_nan=False).encode() + b'\n'
                # One write only. Partial/uncertain storage latches; no append retry.
                if os.write(self.fd, line) != len(line):
                    raise OSError('partial journal write')
                os.fsync(self.fd)
                self.sequence += 1
                self.previous = digest
                return digest
            except BaseException:
                self.failed = True
                raise

    def claim_owner(self):
        """A new BusOwner cannot reset budgets or reader faults in this session."""
        with self._claim_lock:
            if self._owner_claimed:
                raise RuntimeError('session already bound to one owner; no reset')
            self._owner_claimed = True
            self.append('owner_bound_once', {'reader_reset_allowed': False})

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None
        self.closed = True

    @staticmethod
    def inspect(directory):
        """Read-only forensic result, never recovers authorization or resends."""
        content = (Path(directory)/'events.jsonl').read_bytes()
        previous = '0'*64
        rows = []
        try:
            if not content.endswith(b'\n'):
                raise ValueError('truncated journal')
            for index, line in enumerate(content.splitlines()):
                wrapper = json.loads(line)
                row = wrapper['record']
                raw = json.dumps(row, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()
                digest = hashlib.sha256(raw).hexdigest()
                if (digest != wrapper['sha256'] or row['sequence'] != index
                        or row['previous_sha256'] != previous):
                    raise ValueError('journal chain invalid')
                previous = digest
                rows.append(row)
            if not rows or rows[0]['event'] != 'session_created':
                raise ValueError('missing session creation')
        except (ValueError, KeyError, TypeError) as exc:
            return {'integrity_valid': False, 'error': str(exc),
                    'execution_resume_allowed': False, 'records': rows}
        attempts = [r for r in rows if r['event'] == 'motion_intent_durable']
        return {'integrity_valid': True, 'execution_resume_allowed': False,
                'motion_attempts': len(attempts), 'records': rows,
                'physical_arrival_proven': False}
