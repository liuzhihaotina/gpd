"""Local, read-only Linux evidence for an eventual static Owner handover.

No SSH, process signals, serial open, SDK import, or runtime authorization.
/proc observes only processes visible in this PID/mount namespace. Even a
complete zero-holder scan cannot prove host-wide exclusivity or prevent a
future open. A disk module hash cannot attest loaded Python code.
"""
from dataclasses import asdict
import os

from arm_visual_servo_external.runtime.fd_ownership import audit_existing_path
from arm_visual_servo_external.runtime.process_identity import (
    boot_identity, inspect_process, require_same_process,
)


class ReadOnlyHostEvidence:
    """Snapshot identities + fd holders without supplying HostOps actions.

    Never implements quiesce, launch, open, read, or close methods. A future
    privileged supervisor must validate namespace coverage and independently
    enforce serial ownership. ``regular_file`` is for offline tests only.
    """

    def __init__(self, *, boot=boot_identity, inspect=inspect_process,
                 revalidate=require_same_process, audit=audit_existing_path):
        self._boot = boot
        self._inspect = inspect
        self._revalidate = revalidate
        self._audit = audit

    def observe_process(self, pid):
        """Observed executable instance, not a verified loaded module."""
        if type(pid) is not int or pid <= 0:
            raise ValueError('positive_integer_pid_required')
        first = self._inspect(pid)
        self._revalidate(first)
        if first.boot_id != self._boot():
            raise RuntimeError('boot_changed_during_process_observation')
        return {'identity': asdict(first), 'module_sha256': None,
                'loaded_module_attested': False,
                'usable_as_authenticated_owner': False,
                'reasons': ['loaded_module_identity_unproven',
                            'process_may_change_after_observation']}

    def observe_device(self, path='/dev/rrc', *, test_regular_file=False):
        """Read /proc holder evidence without opening target.

        Test regular-file mode is explicit and cannot be mistaken for device
        evidence; no result from this method grants a serial-open permit.
        """
        if not test_regular_file and path != '/dev/rrc':
            raise ValueError('unexpected_device_path')
        if test_regular_file and path == '/dev/rrc':
            raise ValueError('test_regular_file_cannot_target_real_device')
        kind = 'regular_file' if test_regular_file else 'character_device'
        before = self._boot()
        audit = self._audit(path, expected_kind=kind)
        if not isinstance(audit, dict):
            raise ValueError('fd_audit_not_a_record')
        reasons = list(audit.get('reasons', [])) if isinstance(audit.get('reasons'), list) else ['fd_audit_reasons_invalid']
        if audit.get('path') != os.fspath(path):
            reasons.append('fd_target_mismatch')
        if audit.get('scope') != 'processes_visible_in_current_proc_mount_only':
            reasons.append('fd_scope_missing_or_overclaimed')
        if audit.get('scan_complete') is not True:
            reasons.append('fd_scan_incomplete')
        if audit.get('serial_exclusivity_proven') is not False or audit.get('observation_is_atomic') is not False:
            reasons.append('fd_audit_overclaim')
        owners = audit.get('owners')
        if not isinstance(owners, list):
            owners = []
            reasons.append('fd_owners_invalid')
        for owner in owners:
            if not isinstance(owner, dict) or type(owner.get('pid')) is not int or owner['pid'] <= 0:
                reasons.append('fd_owner_identity_invalid')
                continue
            try:
                current = self._inspect(owner['pid'])
                self._revalidate(current)
                if (current.boot_id != owner.get('boot_id')
                        or current.start_ticks != owner.get('start_ticks')
                        or current.exe_sha256 != owner.get('exe_sha256')):
                    reasons.append('fd_owner_instance_changed')
            except (OSError, ValueError, RuntimeError):
                reasons.append('fd_owner_revalidation_gap')
        if self._boot() != before:
            reasons.append('boot_changed_during_fd_scan')
        if test_regular_file:
            reasons.append('synthetic_regular_file_not_character_device')
        return {'schema': 'local-host-observation-only-v1',
                'boot_id': before, 'device_path': os.fspath(path),
                'expected_kind': kind, 'fd_audit': audit,
                'reasons': sorted(set(reasons)),
                'observation_complete_in_visible_proc': not reasons and audit.get('scan_complete') is True,
                'host_wide_exclusivity_proven': False,
                'future_exclusivity_proven': False,
                'loaded_module_attested': False,
                'live_open_allowed': False,
                'synthetic': test_regular_file}


    def discover_original_owner(self, path='/dev/rrc', *, test_regular_file=False):
        """Correlate two fd observations with one process instance; never permit IO.

        No PID or success flag is accepted from a request. One descriptor must
        belong to one stable process in the visible /proc scope. A zero-owner
        or changed/hidden owner is HOLD, not permission to start another one.
        """
        first = self.observe_device(path, test_regular_file=test_regular_file)
        reasons = list(first['reasons'])
        owners = first['fd_audit'].get('owners', [])
        process = None
        if len(owners) != 1:
            reasons.append('exactly_one_original_fd_required')
        elif first['fd_audit'].get('scan_complete') is True:
            try:
                process = self.observe_process(owners[0]['pid'])
                observed = process['identity']
                if (observed['boot_id'] != owners[0]['boot_id']
                        or observed['start_ticks'] != owners[0]['start_ticks']
                        or observed['exe_sha256'] != owners[0]['exe_sha256']):
                    reasons.append('original_owner_instance_mismatch')
            except (OSError, ValueError, RuntimeError, KeyError) as exc:
                reasons.append('original_owner_identity_gap:' + type(exc).__name__)
        second = self.observe_device(path, test_regular_file=test_regular_file)
        reasons.extend(second['reasons'])
        if (first['boot_id'] != second['boot_id']
                or first['fd_audit'].get('owners') != second['fd_audit'].get('owners')
                or any(first['fd_audit'].get(field) != second['fd_audit'].get(field)
                       for field in ('target_dev','target_inode','target_rdev'))):
            reasons.append('device_or_fd_owners_changed_between_scans')
        reasons.extend(('host_proc_scope_not_independently_attested',
                        'loaded_module_identity_unproven',
                        'no_future_serial_exclusion'))
        return {'schema': 'host-owner-discovery-observation-v1',
                'status': 'HOLD', 'reasons': sorted(set(reasons)),
                'original': process, 'first_fd_scan': first,
                'second_fd_scan': second,
                'synthetic': test_regular_file,
                'signal_sent': False, 'device_opened': False,
                'read_allowed': False, 'handover_allowed': False}

    def preflight_report(self, original_pid, *, upstream_pids=(), path='/dev/rrc',
                         test_regular_file=False):
        """Correlate original process and fd scan; NEVER grant a handover.

        Caller supplies a freshly identified original PID. Zero/multiple fd
        owners, incomplete scans and process instance changes all HOLD. This
        cannot attest loaded modules or host-wide namespace coverage.
        """
        if type(original_pid) is not int or original_pid <= 0:
            raise ValueError('original_pid_invalid')
        if (not isinstance(upstream_pids, (list, tuple))
                or any(type(pid) is not int or pid <= 0 or pid == original_pid
                       for pid in upstream_pids)
                or len(set(upstream_pids)) != len(upstream_pids)):
            raise ValueError('upstream_pids_invalid')
        reasons = []
        processes = {}
        for pid in (original_pid, *upstream_pids):
            try:
                processes[str(pid)] = self.observe_process(pid)
            except (OSError, ValueError, RuntimeError) as exc:
                reasons.append('process_identity_gap:' + str(pid) + ':' + type(exc).__name__)
        device = self.observe_device(path, test_regular_file=test_regular_file)
        reasons.extend(device['reasons'])
        owners = device['fd_audit'].get('owners', [])
        original = processes.get(str(original_pid))
        if (original is None or len(owners) != 1 or
                owners[0].get('pid') != original_pid or
                owners[0].get('start_ticks') != original['identity']['start_ticks'] or
                owners[0].get('boot_id') != original['identity']['boot_id']):
            reasons.append('original_serial_owner_not_uniquely_bound')
        if original is not None and any(
                row.get('pid') in upstream_pids for row in owners):
            reasons.append('upstream_still_holds_serial')
        reasons += ['loaded_module_identity_unproven',
                    'host_proc_scope_not_independently_attested',
                    'no_future_serial_exclusion']
        return {'schema': 'host-static-preflight-observation-v1',
                'status': 'HOLD', 'reasons': sorted(set(reasons)),
                'boot_id': device['boot_id'], 'original_pid': original_pid,
                'processes': processes, 'device': device,
                'signals_sent': False, 'serial_opened': False,
                'execution_allowed': False, 'static_reads_allowed': False,
                'motion_authorized': False, 'synthetic': test_regular_file}


__all__ = ['ReadOnlyHostEvidence']
