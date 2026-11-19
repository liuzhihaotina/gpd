"""Pin one Linux process instance with a pidfd; observation only.

pidfd readability signals process exit. Inspect boot/PID/start_ticks/cmdline/exe
both before and after pinning, then before each subsequent observation. This
never signals, stops, launches a process, opens serial or grants IO. The pidfd
cannot authenticate a loaded Python module, disable respawn or exclude a new
serial holder. A failed check latches HOLD for this object; no retry/reset API.
"""
import os
import select

from arm_visual_servo_external.runtime.process_identity import (
    LocalProcessIdentity, inspect_process,
)


class ProcessInstanceHold(RuntimeError):
    pass


class PinnedProcess:
    def __init__(self, expected: LocalProcessIdentity, *, inspect=inspect_process,
                 pidfd_open=None, poll_factory=select.poll):
        if not isinstance(expected, LocalProcessIdentity) or type(expected.pid) is not int or expected.pid <= 0:
            raise ValueError('observed_process_identity_required')
        if pidfd_open is None:
            pidfd_open = getattr(os, 'pidfd_open', None)
        if not callable(pidfd_open):
            raise ProcessInstanceHold('pidfd_unavailable')
        self.expected = expected
        self._inspect = inspect
        self._fd = None
        self.fault = None
        self._pid = os.getpid()
        try:
            if inspect(expected.pid) != expected:
                raise ProcessInstanceHold('identity_changed_before_pidfd_open')
            self._fd = pidfd_open(expected.pid, 0)
            self._poll = poll_factory()
            self._poll.register(self._fd, select.POLLIN | select.POLLHUP | select.POLLERR)
            self.require_alive()
        except BaseException:
            self.close()
            raise

    def require_alive(self):
        if self.fault:
            raise ProcessInstanceHold(self.fault)
        if self._fd is None or self._pid != os.getpid():
            self.fault = 'pidfd_unavailable_or_inherited'
            raise ProcessInstanceHold(self.fault)
        try:
            if self._poll.poll(0):
                raise ProcessInstanceHold('pinned_process_exited')
            if self._inspect(self.expected.pid) != self.expected:
                raise ProcessInstanceHold('pinned_process_identity_changed')
            if self._poll.poll(0):
                raise ProcessInstanceHold('pinned_process_exited')
        except (OSError, ValueError, RuntimeError) as exc:
            self.fault = str(exc) if isinstance(exc, ProcessInstanceHold) else 'pinned_process_observation_gap:' + type(exc).__name__
            raise ProcessInstanceHold(self.fault) from exc
        return {'instance_bound': True, 'pid': self.expected.pid,
                'boot_id': self.expected.boot_id,
                'start_ticks': self.expected.start_ticks,
                'process_alive': True,
                'loaded_module_attested': False,
                'device_exclusivity_proven': False,
                'execution_allowed': False}

    def exit_observed(self):
        """Observe pinned process exit; does not imply no respawn or fd release."""
        if self._fd is None or self._pid != os.getpid():
            raise ProcessInstanceHold('pidfd_unavailable_or_inherited')
        try:
            return bool(self._poll.poll(0))
        except (OSError, ValueError) as exc:
            raise ProcessInstanceHold('pidfd_exit_observation_gap') from exc

    def close(self):
        if self._fd is not None:
            fd, self._fd = self._fd, None
            os.close(fd)

    def __enter__(self):
        self.require_alive()
        return self

    def __exit__(self, *exc):
        self.close()


__all__ = ['PinnedProcess', 'ProcessInstanceHold']
