"""Persistent, locked, append-only session ledger for one configured bus.

Explicit provision once; never recreates a missing event file on reopen. An
unfinished session, fault or damaged ledger forbids another begin. No reset API,
retries, devices or signals. Caller supplies one fixed administrator-controlled
path per bus; alternate paths/deletion by that administrator remain outside this
cooperative boundary. Authorization IDs are replay guards, not authentication.
"""
import hashlib
import json
import os
import stat

from arm_visual_servo_external.runtime.owner_lock import CooperativeOwnerLock


def _encode(row):
    return json.dumps(row, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()


class SessionLedger:
    @classmethod
    def provision(cls, directory, *, bus_id):
        if not isinstance(bus_id, str) or not bus_id.strip():
            raise ValueError('bus identity required')
        os.mkdir(directory, 0o700)
        parent = os.open(os.path.dirname(os.path.abspath(directory)), os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(parent)
        finally:
            os.close(parent)
        with CooperativeOwnerLock(directory) as lock:
            fd = os.open('bus-events.jsonl', os.O_CREAT | os.O_EXCL | os.O_WRONLY |
                         os.O_CLOEXEC | os.O_NOFOLLOW, 0o600, dir_fd=lock._directory_fd)
            try:
                cls._write(fd, 0, '0'*64, 'provisioned', {'bus_id': bus_id})
                os.fsync(lock._directory_fd)
            finally:
                os.close(fd)

    def __init__(self, directory, *, bus_id):
        self.directory, self.bus_id = directory, bus_id
        self.lock = None
        self.fd = None
        self.failed = False
        self.active = None
        self.fault = None
        self.used_authorizations = set()
        self.used_sessions = set()
        self.sequence = 0
        self.previous = '0'*64
        self.pid = None

    @staticmethod
    def _write(fd, sequence, previous, event, data):
        row = {'sequence': sequence, 'previous': previous, 'event': event, 'data': data}
        digest = hashlib.sha256(_encode(row)).hexdigest()
        line = _encode({'record': row, 'sha256': digest}) + b'\n'
        if os.write(fd, line) != len(line):
            raise OSError('partial ledger write; no retry')
        os.fsync(fd)
        return digest

    def __enter__(self):
        if self.lock is not None or self.failed:
            raise RuntimeError('ledger object cannot resume')
        self.lock = CooperativeOwnerLock(self.directory).acquire()
        self.pid = os.getpid()
        try:
            self.fd = os.open('bus-events.jsonl', os.O_RDWR | os.O_APPEND | os.O_CLOEXEC |
                              os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=self.lock._directory_fd)
            info = os.fstat(self.fd)
            if (not stat.S_ISREG(info.st_mode) or info.st_nlink != 1
                    or info.st_uid != os.geteuid() or info.st_mode & 0o077):
                raise PermissionError('private single-link regular ledger required')
            with os.fdopen(os.dup(self.fd), 'rb') as stream:
                raw = stream.read(16*1024*1024 + 1)
            if len(raw) > 16*1024*1024 or not raw or not raw.endswith(b'\n'):
                raise ValueError('missing, oversized or truncated ledger')
            for line in raw.splitlines():
                wrapper = json.loads(line)
                row = wrapper['record']
                digest = hashlib.sha256(_encode(row)).hexdigest()
                if (wrapper['sha256'] != digest or row['sequence'] != self.sequence
                        or row['previous'] != self.previous):
                    raise ValueError('ledger chain invalid')
                self._apply(row['event'], row['data'])
                self.sequence += 1
                self.previous = digest
            self._verify()
            return self
        except BaseException:
            self.failed = True
            self.close()
            raise

    def _apply(self, event, data):
        if self.sequence == 0:
            if event != 'provisioned' or data != {'bus_id': self.bus_id}:
                raise ValueError('ledger bus identity mismatch')
            return
        if self.fault:
            raise ValueError('records after terminal fault')
        if event == 'begin':
            session, authorization = data['session_id'], data['authorization_id']
            if (self.active or session in self.used_sessions
                    or authorization in self.used_authorizations):
                raise ValueError('ledger duplicate or overlapping session')
            self.active = session
            self.used_sessions.add(session)
            self.used_authorizations.add(authorization)
        elif event in ('complete', 'fault'):
            if not self.active or data['session_id'] != self.active:
                raise ValueError('ledger outcome without active session')
            if event == 'fault':
                self.fault = data['reason']
            self.active = None
        else:
            raise ValueError('unknown ledger event')

    def _verify(self):
        if self.failed or self.fd is None or self.pid != os.getpid():
            raise RuntimeError('ledger unavailable or inherited by child')
        self.lock.verify()
        named = os.stat('bus-events.jsonl', dir_fd=self.lock._directory_fd, follow_symlinks=False)
        opened = os.fstat(self.fd)
        if opened.st_nlink != 1 or (named.st_dev, named.st_ino) != (opened.st_dev, opened.st_ino):
            self.failed = True
            raise RuntimeError('ledger file replaced')

    def _append(self, event, data):
        self._verify()
        try:
            digest = self._write(self.fd, self.sequence, self.previous, event, data)
            self._apply(event, data)
            self.sequence += 1
            self.previous = digest
        except BaseException:
            self.failed = True
            raise

    def begin(self, *, session_id, authorization_id):
        self._verify()
        if any(not isinstance(v, str) or not v.strip() for v in (session_id, authorization_id)):
            raise ValueError('explicit session and authorization identifiers required')
        if self.fault or self.active:
            raise RuntimeError('persistent HOLD: fault or interrupted session')
        if authorization_id in self.used_authorizations or session_id in self.used_sessions:
            raise RuntimeError('session/authorization already consumed')
        self._append('begin', {'session_id': session_id, 'authorization_id': authorization_id})

    def active_evidence(self, *, session_id, authorization_id):
        """Observe this locked ledger's current consumed session, not approval truth."""
        self._verify()
        if (self.fault is not None or self.active != session_id
                or authorization_id not in self.used_authorizations):
            raise RuntimeError('ledger does not hold this consumed active session')
        return {'integrity_valid': True, 'active': self.active, 'fault': self.fault,
                'authorization_consumed': True,
                'scope': 'locked_ledger_observation_not_authenticated_approval'}

    def finish(self, *, fault=None):
        if not self.active:
            raise RuntimeError('no active ledger session')
        if fault is not None and (not isinstance(fault, str) or not fault):
            raise ValueError('nonempty fault reason required')
        data = {'session_id': self.active}
        if fault is not None:
            data['reason'] = fault
        self._append('fault' if fault is not None else 'complete', data)

    def close(self):
        # Closing never clears active/fault or authorizes a restart.
        if self.pid is not None and self.pid != os.getpid():
            raise RuntimeError('child must not close parent ledger')
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None
        if self.lock is not None:
            self.lock.close()
        self.failed = True

    def __exit__(self, *exc):
        self.close()
