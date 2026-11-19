"""Best-effort Linux fd observation, not device exclusivity enforcement.

Never opens the target, signals a process, or closes another process's fd.
Only processes visible in this /proc mount are covered. Permission failures,
disappearing metadata and target replacement make the scan incomplete. Even
an otherwise complete zero-owner scan is a past observation, not a guarantee
against a subsequent open. Production requires supervised quiescence and an
independent exclusion mechanism.
"""
from dataclasses import asdict, dataclass
import os
from pathlib import Path
import stat

from arm_visual_servo_external.runtime.process_identity import inspect_process, require_same_process


@dataclass(frozen=True)
class FDOwner:
    pid: int
    fd: int
    boot_id: str
    start_ticks: int
    exe_device: int
    exe_inode: int
    exe_sha256: str


def _identity(info):
    if stat.S_ISCHR(info.st_mode):
        # Different nodes/aliases for the same character device can have
        # different filesystem inodes. Major/minor, not inode, identifies it.
        return ('character_device', info.st_rdev)
    return ('regular_file', info.st_dev, info.st_ino)


def audit_existing_path(path, *, expected_kind='regular_file'):
    """Observe existing regular-file or character-device holders without open.

    scan_complete means no detected gaps in this /proc scan, not global host
    visibility or atomicity. File/executable hashes remain observations only.
    """
    p = Path(path)
    reasons = []
    owners = []

    def result(target=None):
        row = {'path': str(p), 'target_present': target is not None,
               'owners': sorted(owners, key=lambda x: (x['pid'], x['fd'])),
               'scan_complete': not reasons, 'reasons': sorted(set(reasons)),
               'scope': 'processes_visible_in_current_proc_mount_only',
               'observation_is_atomic': False, 'serial_exclusivity_proven': False}
        if target is not None:
            row.update(target_dev=target.st_dev, target_inode=target.st_ino,
                       target_rdev=target.st_rdev)
        return row

    if expected_kind not in ('regular_file', 'character_device'):
        reasons.append('unsupported_target_kind')
        return result()
    try:
        target = p.stat()
    except OSError as exc:
        reasons.append('target_missing' if isinstance(exc, FileNotFoundError)
                       else 'target_unreadable:' + type(exc).__name__)
        return result()
    check = stat.S_ISREG if expected_kind == 'regular_file' else stat.S_ISCHR
    if not check(target.st_mode):
        reasons.append('target_not_' + expected_kind)
        return result(target)
    key = _identity(target)
    try:
        pids = list(Path('/proc').iterdir())
    except OSError as exc:
        reasons.append('proc_scan_failed:' + type(exc).__name__)
        return result(target)
    for entry in pids:
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        directory_fd = None
        try:
            # Keep directory open during enumeration: otherwise /proc/self/fd
            # would contain the iterator's just-closed fd on every scan.
            directory_fd = os.open(entry / 'fd', os.O_RDONLY | os.O_DIRECTORY | os.O_CLOEXEC)
            for fd_name in os.listdir(directory_fd):
                if not fd_name.isdigit():
                    continue
                try:
                    info = os.stat(fd_name, dir_fd=directory_fd)
                    if not check(info.st_mode) or _identity(info) != key:
                        continue
                    identity = inspect_process(pid)
                    require_same_process(identity)
                    after = os.stat(fd_name, dir_fd=directory_fd)
                    if not check(after.st_mode) or _identity(after) != key:
                        raise RuntimeError('fd changed during identity observation')
                    owners.append(asdict(FDOwner(pid, int(fd_name), identity.boot_id,
                                                 identity.start_ticks, identity.exe_device,
                                                 identity.exe_inode, identity.exe_sha256)))
                except (OSError, ValueError, RuntimeError) as exc:
                    reasons.append('fd_observation_gap:' + type(exc).__name__)
        except OSError as exc:
            reasons.append('process_fd_directory_gap:' + type(exc).__name__)
        finally:
            if directory_fd is not None:
                os.close(directory_fd)
    try:
        after = p.stat()
        if (not check(after.st_mode) or _identity(after) != key
                or (target.st_dev, target.st_ino) != (after.st_dev, after.st_ino)):
            reasons.append('target_changed_during_scan')
    except OSError:
        reasons.append('target_disappeared_during_scan')
    return result(target)
