"""Read one local Linux process identity; never signals or opens a device.

Hash raw cmdline without returning its possibly secret contents. A disk module
hash is NOT proof of which Python source is loaded in another process. Identity
is an observation, not a lock on future exec/exit; pidfd/supervised launch and
fresh revalidation remain necessary before a production transition.
"""
from dataclasses import dataclass
import hashlib
import os
from pathlib import Path
import stat


@dataclass(frozen=True)
class LocalProcessIdentity:
    pid: int
    boot_id: str
    start_ticks: int
    argv_sha256: str
    exe_sha256: str
    exe_device: int
    exe_inode: int


def parse_start_ticks(content, expected_pid):
    """Parse /proc/PID/stat even when comm contains spaces or parentheses."""
    head, sep, fields = content.rpartition(') ')
    if not sep or head.split(' (', 1)[0] != str(expected_pid):
        raise ValueError('invalid process stat identity')
    tail = fields.split()
    if len(tail) < 20 or tail[0] in ('Z', 'X', 'x'):
        raise ValueError('process missing, dead or zombie')
    ticks = int(tail[19])  # field 22; tail starts at field 3
    if ticks <= 0:
        raise ValueError('invalid process start ticks')
    return ticks


def _read_at(directory_fd, name, limit):
    fd = os.open(name, os.O_RDONLY | os.O_CLOEXEC, dir_fd=directory_fd)
    try:
        data = os.read(fd, limit + 1)
        if not data or len(data) > limit:
            raise ValueError('empty or oversized process metadata')
        return data
    finally:
        os.close(fd)


def boot_identity():
    boot = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    if not boot:
        raise ValueError('missing boot identity')
    return boot


def inspect_process(pid):
    if type(pid) is not int or pid <= 0:
        raise ValueError('positive integer PID required')
    boot = boot_identity()
    directory_fd = os.open('/proc/' + str(pid), os.O_RDONLY | os.O_DIRECTORY | os.O_CLOEXEC)
    try:
        first = parse_start_ticks(_read_at(directory_fd, 'stat', 16384).decode(), pid)
        argv = _read_at(directory_fd, 'cmdline', 1024 * 1024)
        exe_fd = os.open('exe', os.O_RDONLY | os.O_CLOEXEC, dir_fd=directory_fd)
        try:
            info = os.fstat(exe_fd)
            if not stat.S_ISREG(info.st_mode):
                raise ValueError('executable must be a regular file')
            digest = hashlib.sha256()
            while True:
                block = os.read(exe_fd, 1024 * 1024)
                if not block:
                    break
                digest.update(block)
            exe_hash = digest.hexdigest()
            after_info = os.stat('exe', dir_fd=directory_fd)
            if (info.st_dev, info.st_ino) != (after_info.st_dev, after_info.st_ino):
                raise RuntimeError('process executable changed during observation')
        finally:
            os.close(exe_fd)
        last = parse_start_ticks(_read_at(directory_fd, 'stat', 16384).decode(), pid)
        argv_after = _read_at(directory_fd, 'cmdline', 1024 * 1024)
        if first != last or argv_after != argv or boot_identity() != boot:
            raise RuntimeError('process identity changed during observation')
        return LocalProcessIdentity(pid, boot, first, hashlib.sha256(argv).hexdigest(),
                                    exe_hash, info.st_dev, info.st_ino)
    finally:
        os.close(directory_fd)


def require_same_process(expected):
    current = inspect_process(expected.pid)
    if current != expected:
        raise RuntimeError('process instance or executable identity changed')
    return current
