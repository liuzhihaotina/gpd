"""One-process, read-only observation lease for static Owner handover.

Unlike per-SSH-request state files, this object retains pidfds and the locked
bus ledger while it runs. It does not signal processes, launch an Owner, open
serial, query hardware, or grant a read permit. Device fd scans remain
non-atomic/current-/proc-only; loaded Python module and respawn prevention are
unproven. Production requires a separately reviewed long-lived host service
with authenticated IPC, process quiescence, and an independent exclusion
mechanism. Never instantiate this from a one-shot SSH helper and call it a
handover.
"""
from dataclasses import asdict
import os

from arm_visual_servo_external.remote.host_observation import ReadOnlyHostEvidence
from arm_visual_servo_external.remote.pidfd_instance import PinnedProcess
from arm_visual_servo_external.runtime.process_identity import inspect_process


class ObservationHold(RuntimeError):
    pass


class HostObservationLease:
    """Bind one observed Owner instance; fail closed on every evidence gap."""
    def __init__(self, *, ledger, session_id, authorization_id, observer=None,
                 pin_factory=PinnedProcess, inspect=inspect_process,
                 device='/dev/rrc', test_regular_file=False):
        if ledger is None or any(not isinstance(v, str) or not v.strip()
                                  for v in (session_id, authorization_id)):
            raise ValueError('locked active ledger and session binding required')
        if device != '/dev/rrc' and not test_regular_file:
            raise ValueError('fixed_device_required')
        if device == '/dev/rrc' and test_regular_file:
            raise ValueError('test_regular_file_cannot_target_device')
        self.ledger = ledger
        self.session_id = session_id
        self.authorization_id = authorization_id
        self.observer = observer if observer is not None else ReadOnlyHostEvidence()
        self.pin_factory = pin_factory
        self.inspect = inspect
        self.device = device
        self.test_regular_file = test_regular_file
        self.pin = None
        self.identity = None
        self.fault = None
        self.closed = False
        # A borrowed active ledger stays locked by caller for the lifetime of
        # this lease; this constructor does not consume or complete it.
        self._ledger_check()

    def _ledger_check(self):
        return self.ledger.active_evidence(session_id=self.session_id,
                                           authorization_id=self.authorization_id)

    def _hold(self, reason):
        self.fault = self.fault or reason
        raise ObservationHold(self.fault)

    def _scan(self):
        report = self.observer.observe_device(
            self.device, test_regular_file=self.test_regular_file)
        if not isinstance(report, dict) or report.get('synthetic') is not self.test_regular_file:
            self._hold('device_observation_provenance_invalid')
        reasons = set(report.get('reasons', ()))
        # Fake regular-file marker is expected only in explicit local tests.
        if self.test_regular_file:
            reasons.discard('synthetic_regular_file_not_character_device')
        audit = report.get('fd_audit')
        if (reasons or not isinstance(audit, dict)
                or audit.get('scan_complete') is not True
                or audit.get('serial_exclusivity_proven') is not False
                or audit.get('observation_is_atomic') is not False):
            self._hold('fd_scan_incomplete_or_overclaimed')
        return report

    def bind_original(self, pid):
        if self.closed or self.fault or self.pin is not None:
            self._hold('observation_lease_consumed')
        if type(pid) is not int or pid <= 0:
            self._hold('original_pid_invalid')
        try:
            self._ledger_check()
            before = self._scan()
            owners = before['fd_audit'].get('owners', ())
            if not isinstance(owners, list) or len(owners) != 1 or owners[0].get('pid') != pid:
                self._hold('original_not_unique_fd_holder')
            observed = self.inspect(pid)
            if (owners[0].get('boot_id') != observed.boot_id
                    or owners[0].get('start_ticks') != observed.start_ticks
                    or owners[0].get('exe_sha256') != observed.exe_sha256):
                self._hold('owner_fd_instance_mismatch')
            self.pin = self.pin_factory(observed)
            self.identity = observed
            self._check_bound()
            return self.report()
        except BaseException as exc:
            self.fault = self.fault or (type(exc).__name__ + ':' + str(exc))
            self.close()
            if isinstance(exc, ObservationHold):
                raise
            raise ObservationHold(self.fault) from exc

    def _check_bound(self):
        if self.pin is None or self.identity is None:
            self._hold('original_not_bound')
        self._ledger_check()
        self.pin.require_alive()
        report = self._scan()
        owners = report['fd_audit'].get('owners', ())
        if (report['boot_id'] != self.identity.boot_id
                or not isinstance(owners, list) or len(owners) != 1
                or owners[0].get('pid') != self.identity.pid
                or owners[0].get('boot_id') != self.identity.boot_id
                or owners[0].get('start_ticks') != self.identity.start_ticks
                or owners[0].get('exe_sha256') != self.identity.exe_sha256):
            self._hold('original_owner_or_fd_changed')
        self._ledger_check()

    def revalidate(self):
        if self.closed or self.fault:
            self._hold(self.fault or 'observation_lease_closed')
        try:
            self._check_bound()
            return self.report()
        except BaseException as exc:
            self.fault = self.fault or (type(exc).__name__ + ':' + str(exc))
            if isinstance(exc, ObservationHold):
                raise
            raise ObservationHold(self.fault) from exc

    def observe_original_exit_and_fd_release(self):
        """After external quiescence, observe exit + zero visible fd owners.

        Does not signal original, prevent respawn, or permit next Owner open.
        Original pidfd stays held for same-instance verification.
        """
        if self.closed or self.fault or self.pin is None or self.identity is None:
            self._hold('original_observation_lease_unavailable')
        try:
            self._ledger_check()
            if self.pin.exit_observed() is not True:
                self._hold('original_process_exit_not_observed')
            report=self._scan()
            if report['boot_id'] != self.identity.boot_id:
                self._hold('boot_changed_after_original_exit')
            owners=report['fd_audit'].get('owners')
            if owners != []:
                self._hold('serial_fd_owner_present_after_original_exit')
            self._ledger_check()
            return {'schema':'host-original-release-observation-v1',
                    'status':'HOLD', 'original_pid':self.identity.pid,
                    'original_exit_observed':True,
                    'visible_fd_owners':[],
                    'synthetic':self.test_regular_file,
                    'host_wide_exclusivity_proven':False,
                    'respawn_prevented':False,
                    'future_serial_exclusivity_proven':False,
                    'open_allowed':False,
                    'hardware_read_allowed':False}
        except BaseException as exc:
            self.fault=self.fault or (type(exc).__name__+':'+str(exc))
            if isinstance(exc,ObservationHold):
                raise
            raise ObservationHold(self.fault) from exc

    def report(self):
        return {'schema': 'host-observation-lease-v1',
                'status': 'HOLD', 'fault': self.fault,
                'original_identity': asdict(self.identity) if self.identity else None,
                'pidfd_held': self.pin is not None and not self.closed,
                'ledger_session_bound': self.pin is not None and not self.closed,
                'synthetic': self.test_regular_file,
                'loaded_module_attested': False,
                'host_namespace_coverage_proven': False,
                'future_serial_exclusivity_proven': False,
                'quiesce_allowed': False, 'open_allowed': False,
                'hardware_read_allowed': False, 'motion_authorized': False}

    def close(self):
        if self.pin is not None:
            pin, self.pin = self.pin, None
            pin.close()
        self.closed = True

    def __enter__(self):
        if self.closed:
            self._hold('observation_lease_closed')
        return self

    def __exit__(self, *exc):
        self.close()


__all__ = ['HostObservationLease', 'ObservationHold']
