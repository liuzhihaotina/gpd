"""Pure policy model for exclusive serial-owner handover; performs no I/O.

No process signaling, subprocess launch, lock/open of serial, ROS calls, or
hardware requests. Decisions are evidence checks only. A production supervisor
needs separately reviewed OS enforcement and explicit authorization.
"""
from dataclasses import dataclass
from enum import Enum


class Phase(str, Enum):
    EMPTY='EMPTY'
    ORIGINAL_IDENTIFIED='ORIGINAL_IDENTIFIED'
    QUIESCE_OBSERVED='QUIESCE_OBSERVED'
    PORT_RELEASED='PORT_RELEASED'
    STATIC_START_AUTHORIZED='STATIC_START_AUTHORIZED'
    EXTERNAL_OWNER_OBSERVED='EXTERNAL_OWNER_OBSERVED'
    STATIC_READS_COMPLETE='STATIC_READS_COMPLETE'
    HOLD='HOLD'


@dataclass(frozen=True)
class ProcessIdentity:
    pid: int
    boot_id: str
    argv_sha256: str
    module_sha256: str
    owns_serial: bool
    # Caller must obtain from same process instance, e.g. /proc/<pid>/stat
    # starttime ticks. PID alone is vulnerable to reuse.
    start_ticks: int = 0
    exe_sha256: str = ''


class StaticHandoverPolicy:
    """Evidence-driven state machine. Cannot itself stop/start any process."""
    READ_ORDER=(6,5,4,3,2,1)

    def __init__(self):
        self.phase=Phase.EMPTY
        self.boot_id=None
        self.original=None
        self.original_upstream=()
        self.external=None
        self.authorization_id=None
        self.read_index=0
        self.pending_read_id=None
        self.events=[]
        self.fault=None

    def _hold(self, reason):
        self.fault=reason;self.phase=Phase.HOLD
        self.events.append({'event':'HOLD','reason':reason})
        return {'phase':self.phase.value,'allowed':False,'reason':reason}

    @staticmethod
    def _hash_ok(h):
        return isinstance(h,str) and len(h)==64 and all(c in '0123456789abcdef' for c in h)

    def identify_original(self, *, boot_id, owner, upstream):
        if self.phase is not Phase.EMPTY:return self._hold('unexpected_identity_transition')
        if not boot_id or not isinstance(owner,ProcessIdentity) or owner.boot_id!=boot_id or not owner.owns_serial:
            return self._hold('original_owner_identity_invalid')
        if (owner.pid<=0 or owner.start_ticks<=0 or not self._hash_ok(owner.argv_sha256)
                or not self._hash_ok(owner.module_sha256) or not self._hash_ok(owner.exe_sha256)):
            return self._hold('original_owner_identity_or_hash_invalid')
        upstream=tuple(upstream)
        if (len({p.pid for p in upstream})!=len(upstream)
                or any(p.boot_id!=boot_id or p.pid<=0 or p.start_ticks<=0
                       or not self._hash_ok(p.argv_sha256) or not self._hash_ok(p.module_sha256)
                       or not self._hash_ok(p.exe_sha256) for p in upstream)):
            return self._hold('upstream_process_identity_invalid')
        self.boot_id=boot_id;self.original=owner;self.original_upstream=upstream
        self.phase=Phase.ORIGINAL_IDENTIFIED
        self.events.append({'event':'original_identity_recorded','owner_pid':owner.pid,'upstream_pids':[p.pid for p in upstream]})
        return {'phase':self.phase.value,'allowed':True,'io_performed':False}

    def observe_quiesced(self, *, remaining_pids, boot_id):
        if self.phase is not Phase.ORIGINAL_IDENTIFIED:return self._hold('quiesce_out_of_order')
        if boot_id!=self.boot_id:return self._hold('boot_changed')
        expected={self.original.pid,*[p.pid for p in self.original_upstream]}
        remaining=set(remaining_pids)
        if not expected.isdisjoint(remaining):return self._hold('original_or_upstream_process_still_running')
        self.phase=Phase.QUIESCE_OBSERVED
        self.events.append({'event':'quiesce_observed','remaining_pids':sorted(remaining)})
        return {'phase':self.phase.value,'allowed':True,'io_performed':False}

    def observe_port_released(self, *, open_fd_owners, boot_id):
        if self.phase is not Phase.QUIESCE_OBSERVED:return self._hold('port_check_out_of_order')
        if boot_id!=self.boot_id:return self._hold('boot_changed')
        if open_fd_owners:return self._hold('serial_fd_still_owned')
        self.phase=Phase.PORT_RELEASED
        self.events.append({'event':'port_release_observed','owners':[]})
        return {'phase':self.phase.value,'allowed':True,'io_performed':False}

    def authorize_static_owner_start(self, *, authorization_id, mode, owner_argv_sha256,
                                     owner_module_sha256, owner_start_ticks=None, owner_exe_sha256=None,
                                     live_action_enabled=False):
        if self.phase is not Phase.PORT_RELEASED:return self._hold('owner_start_out_of_order')
        if not isinstance(authorization_id,str) or not authorization_id.strip():return self._hold('explicit_authorization_id_required')
        if mode!='static_read_only' or live_action_enabled is not False:return self._hold('static_read_only_mode_required')
        if (not self._hash_ok(owner_argv_sha256) or not self._hash_ok(owner_module_sha256)
                or type(owner_start_ticks) is not int or owner_start_ticks<=0
                or not self._hash_ok(owner_exe_sha256)):
            return self._hold('external_owner_identity_invalid')
        self.authorization_id=authorization_id
        self.expected_owner_identity=(owner_argv_sha256,owner_module_sha256,owner_start_ticks,owner_exe_sha256)
        self.phase=Phase.STATIC_START_AUTHORIZED
        self.events.append({'event':'static_start_authorized_for_caller','authorization_id':authorization_id,'launch_performed':False})
        return {'phase':self.phase.value,'allowed':True,'launch_performed':False,'io_performed':False}

    def observe_external_owner(self, *, boot_id, owner, open_fd_owners, live_action_enabled):
        if self.phase is not Phase.STATIC_START_AUTHORIZED:return self._hold('external_owner_observation_out_of_order')
        if boot_id!=self.boot_id:return self._hold('boot_changed')
        if (not isinstance(owner,ProcessIdentity) or owner.boot_id!=boot_id or owner.pid<=0
                or owner.start_ticks<=0 or not owner.owns_serial
                or not self._hash_ok(owner.argv_sha256)
                or not self._hash_ok(owner.module_sha256) or not self._hash_ok(owner.exe_sha256)):
            return self._hold('external_owner_identity_invalid')
        if ((owner.argv_sha256,owner.module_sha256,owner.start_ticks,owner.exe_sha256)
                != self.expected_owner_identity):
            if (owner.argv_sha256,owner.module_sha256,owner.exe_sha256)==(
                    self.expected_owner_identity[0],self.expected_owner_identity[1],self.expected_owner_identity[3]):
                return self._hold('external_owner_start_instance_mismatch')
            return self._hold('external_owner_hash_mismatch')
        if set(open_fd_owners)!={owner.pid}:return self._hold('serial_not_exclusively_owned_by_external_owner')
        if live_action_enabled is not False:return self._hold('live_action_path_enabled')
        self.external=owner;self.phase=Phase.EXTERNAL_OWNER_OBSERVED
        self.events.append({'event':'external_static_owner_observed','owner_pid':owner.pid,'live_action_enabled':False})
        return {'phase':self.phase.value,'allowed':True,'io_performed':False}

    def next_static_read_id(self, *, boot_id, current_open_fd_owners):
        """Return next single ID as policy only; caller must not treat as I/O result."""
        if self.phase is not Phase.EXTERNAL_OWNER_OBSERVED:return self._hold('read_out_of_order')
        if boot_id!=self.boot_id:return self._hold('boot_changed')
        if set(current_open_fd_owners)!={self.external.pid}:return self._hold('serial_owner_changed')
        if self.pending_read_id is not None:
            return self._hold('prior_read_outcome_missing_no_next_permit')
        if self.read_index>=len(self.READ_ORDER):
            self.phase=Phase.STATIC_READS_COMPLETE
            return {'phase':self.phase.value,'servo_id':None,'allowed':False,'reason':'six_read_budget_exhausted'}
        sid=self.READ_ORDER[self.read_index];self.read_index+=1
        self.pending_read_id=sid
        self.events.append({'event':'single_static_read_policy_permit','servo_id':sid,'sequence':self.read_index,'hardware_io_performed':False})
        return {'phase':self.phase.value,'servo_id':sid,'allowed':True,'hardware_io_performed':False,'retry_allowed':False}

    def record_read_outcome(self, *, servo_id, matched, status):
        if self.phase is not Phase.EXTERNAL_OWNER_OBSERVED or self.pending_read_id is None:
            return self._hold('read_outcome_out_of_order')
        expected=self.pending_read_id
        if servo_id!=expected:return self._hold('read_outcome_id_mismatch')
        if matched is not True or status!='matching_reply_received':return self._hold('static_read_failed_no_retry')
        self.pending_read_id=None
        self.events.append({'event':'single_static_read_matched','servo_id':servo_id,'retry_allowed':False})
        if self.read_index==len(self.READ_ORDER):self.phase=Phase.STATIC_READS_COMPLETE
        return {'phase':self.phase.value,'allowed':self.phase is Phase.EXTERNAL_OWNER_OBSERVED,'retry_allowed':False,'io_performed':False}

    def rollback_policy(self):
        """Never resumes/relaunches the original process automatically."""
        self.phase=Phase.HOLD;self.fault='manual_recovery_required_no_auto_resume'
        self.events.append({'event':'rollback_hold','old_owner_auto_resume':False})
        return {'phase':self.phase.value,'old_owner_auto_resume':False,'motion_allowed':False,'reason':self.fault}
