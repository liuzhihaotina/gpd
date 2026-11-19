"""Nonblocking cooperative lock for external-owner processes, not serial ports.

Use one administrator-selected private directory/name for ALL sessions of a
physical bus. This cannot exclude the vendor driver, privileged processes or
clients using another lock path. Never unlink the lock inode on release. No
serial, subprocess, ROS, signal, device open or automatic recovery operations.
"""
import fcntl
import os
import stat


class CooperativeOwnerLock:
    def __init__(self, directory, name='external-owner.lock'):
        if not isinstance(name, str) or not name or name in ('.', '..') or '/' in name:
            raise ValueError('plain lock filename required')
        self.directory = directory
        self.name = name
        self._directory_fd = None
        self._fd = None
        self._pid = None
        self._used = False

    def acquire(self):
        if self._used:
            raise RuntimeError('lock object is single-use; no implicit recovery')
        self._used = True
        directory_fd = os.open(self.directory, os.O_RDONLY | os.O_DIRECTORY |
                               os.O_CLOEXEC | os.O_NOFOLLOW)
        fd = None
        locked = False
        try:
            directory_info = os.fstat(directory_fd)
            if directory_info.st_uid != os.geteuid() or directory_info.st_mode & 0o077:
                raise PermissionError('private owner-controlled lock directory required')
            fd = os.open(self.name, os.O_RDWR | os.O_CREAT | os.O_CLOEXEC | os.O_NOFOLLOW |
                         os.O_NONBLOCK, 0o600, dir_fd=directory_fd)
            info = os.fstat(fd)
            if (not stat.S_ISREG(info.st_mode) or info.st_nlink != 1
                    or info.st_uid != os.geteuid() or info.st_mode & 0o077):
                raise PermissionError('regular private single-link lock file required')
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            locked = True
            self._directory_fd, self._fd, self._pid = directory_fd, fd, os.getpid()
            self.verify()
            return self
        except BaseException:
            self._directory_fd = self._fd = self._pid = None
            if fd is not None:
                if locked:
                    fcntl.flock(fd, fcntl.LOCK_UN)
                os.close(fd)
            os.close(directory_fd)
            raise

    def verify(self):
        if self._fd is None or os.getpid() != self._pid:
            raise RuntimeError('no lock held by this process instance')
        opened = os.fstat(self._fd)
        try:
            named = os.stat(self.name, dir_fd=self._directory_fd, follow_symlinks=False)
        except FileNotFoundError as exc:
            raise RuntimeError('lock inode removed; handover forbidden') from exc
        if (not stat.S_ISREG(named.st_mode) or opened.st_nlink != 1
                or (opened.st_dev, opened.st_ino) != (named.st_dev, named.st_ino)):
            raise RuntimeError('lock inode removed or replaced; handover forbidden')
        return {'held_by_current_process': True, 'serial_exclusivity_proven': False}

    def close(self):
        if self._fd is None:
            return
        if os.getpid() != self._pid:
            raise RuntimeError('forked child must not unlock parent lock')
        fd, directory_fd = self._fd, self._directory_fd
        self._fd = self._directory_fd = self._pid = None
        try:
            fcntl.flock(fd, fcntl.LOCK_UN)
        finally:
            try:
                os.close(fd)
            finally:
                os.close(directory_fd)

    def __enter__(self):
        return self.acquire()

    def __exit__(self, *exc):
        self.close()
