"""Fail-closed composition of static-owner handover evidence.

Pure evaluator. No process, fd, ledger, ROS, serial or signal operations.
Evidence producers must be independently supervised; this function cannot
make observations atomic or authenticate caller-supplied dictionaries.
"""
from dataclasses import dataclass, asdict
import math


@dataclass(frozen=True)
class PreflightResult:
    accepted: bool
    reasons: tuple
    mode: str
    motion_enabled: bool
    hardware_io_allowed: bool
    static_reads_allowed: bool
    auto_resume_allowed: bool


def evaluate(*, boot_id, session_id, original_identity, upstream_identities,
             remaining_original_pids, fd_audit, lock_status, ledger_status,
             mode, live_action_enabled, external_owner=None,
             policy_phase=None):
    reasons=[]
    if not isinstance(boot_id,str) or not boot_id: reasons.append('boot_id_missing')
    if not isinstance(session_id,str) or not session_id: reasons.append('session_id_missing')
    def valid_hash(value):
        return (isinstance(value,str) and len(value)==64
                and all(c in '0123456789abcdef' for c in value))
    def identity_valid(item):
        return (isinstance(item,dict) and type(item.get('pid')) is int and item['pid']>0
                and type(item.get('start_ticks')) is int and item['start_ticks']>0
                and item.get('boot_id')==boot_id
                and all(valid_hash(item.get(k)) for k in ('argv_sha256','module_sha256','exe_sha256')))
    valid_remaining=(isinstance(remaining_original_pids,(list,tuple))
                     and all(type(x) is int and x>0 for x in remaining_original_pids))
    remaining=set(remaining_original_pids) if valid_remaining else set()
    if not isinstance(original_identity,dict): reasons.append('original_identity_missing')
    else:
        for key in ('pid','start_ticks','boot_id','argv_sha256','module_sha256','exe_sha256'):
            if key not in original_identity: reasons.append('original_'+key+'_missing')
        if not identity_valid(original_identity): reasons.append('original_identity_invalid')
        if original_identity.get('boot_id') != boot_id: reasons.append('original_boot_mismatch')
        if type(original_identity.get('pid')) is int and original_identity['pid'] in remaining:
            reasons.append('original_process_still_present')
    if not isinstance(upstream_identities,(list,tuple)): reasons.append('upstream_identity_missing')
    else:
        for item in upstream_identities:
            if not identity_valid(item):
                reasons.append('upstream_identity_invalid')
            elif item['pid'] in remaining:
                reasons.append('upstream_process_still_present')
    if not valid_remaining:
        reasons.append('remaining_pid_observation_invalid')
    if not isinstance(fd_audit,dict):
        reasons.append('fd_audit_missing')
    else:
        if fd_audit.get('scan_complete') is not True: reasons.append('fd_scan_incomplete')
        if fd_audit.get('owners') != []: reasons.append('serial_target_has_fd_owner')
        if fd_audit.get('serial_exclusivity_proven') is not False: reasons.append('fd_audit_overclaim')
        if fd_audit.get('observation_is_atomic') is not False: reasons.append('fd_atomicity_overclaim')
    if not isinstance(lock_status,dict): reasons.append('owner_lock_missing')
    else:
        if lock_status.get('held_by_current_process') is not True: reasons.append('owner_lock_not_held')
        if lock_status.get('serial_exclusivity_proven') is not False: reasons.append('lock_overclaim')
    if not isinstance(ledger_status,dict): reasons.append('ledger_missing')
    else:
        if ledger_status.get('integrity_valid') is not True: reasons.append('ledger_integrity_invalid')
        if ledger_status.get('active') != session_id: reasons.append('ledger_session_mismatch')
        if 'fault' not in ledger_status: reasons.append('ledger_fault_evidence_missing')
        if ledger_status.get('fault') is not None: reasons.append('ledger_persistent_fault')
        if ledger_status.get('authorization_consumed') is not True: reasons.append('ledger_authorization_not_consumed')
    if mode != 'static_read_only': reasons.append('static_read_only_mode_required')
    if live_action_enabled is not False: reasons.append('live_action_path_enabled')
    if external_owner is None:
        reasons.append('external_owner_identity_missing')
    else:
        if not isinstance(external_owner,dict): reasons.append('external_owner_identity_invalid')
        else:
            for key in ('pid','start_ticks','boot_id','argv_sha256','module_sha256','exe_sha256'):
                if key not in external_owner: reasons.append('external_'+key+'_missing')
            if not identity_valid(external_owner): reasons.append('external_owner_identity_invalid')
            if external_owner.get('boot_id') != boot_id: reasons.append('external_boot_mismatch')
            if type(external_owner.get('pid')) is int and external_owner['pid'] in remaining:
                reasons.append('external_pid_overlaps_original')
            if isinstance(original_identity,dict) and external_owner.get('pid')==original_identity.get('pid'):
                reasons.append('external_pid_equals_original')
    if policy_phase != 'STATIC_START_AUTHORIZED':
        reasons.append('handover_policy_phase_invalid')
    unique=sorted(set(reasons))
    return asdict(PreflightResult(not unique,tuple(unique),mode,False,False,not unique,False))
