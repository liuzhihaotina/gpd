"""Host-side, fail-closed static Owner control-plane model.

One JSON request per invocation over SSH to the robot host. It owns
persistent session state and coordinates an injected HostOps adapter; it does
not implement SSH or access the robot when imported. Production CLI and
non-synthetic construction are hard-denied until an authenticated, reviewed
long-lived host service and independent serial exclusion are installed.

The helper accepts only fixed static-read actions. It never accepts shell text,
filesystem paths, process IDs, device paths, or arbitrary commands from caller.
"""
from dataclasses import dataclass, asdict
from enum import Enum
import fcntl
import json
import os
from pathlib import Path
import tempfile
import stat
import sys


PROTOCOL = 'aurora-static-control-v1'
READ_ORDER = (6, 5, 4, 3, 2, 1)
DEVICE = '/dev/rrc'
STATE_ROOT = Path('/home/pi/.local/state/aurora-static-owner')
MAX_LINE = 65536


class ControlError(RuntimeError):
    pass


class Phase(str, Enum):
    EMPTY='EMPTY'
    TARGET_VERIFIED='TARGET_VERIFIED'
    ORIGINAL_OBSERVED='ORIGINAL_OBSERVED'
    QUIESCED='QUIESCED'
    PORT_RELEASED='PORT_RELEASED'
    OWNER_PARKED='OWNER_PARKED'
    OPEN_AUTHORIZED='OPEN_AUTHORIZED'
    OWNER_OPEN='OWNER_OPEN'
    READS_COMPLETE='READS_COMPLETE'
    CLOSED='CLOSED'
    HOLD='HOLD'


@dataclass
class SessionState:
    protocol: str
    authorization_id: str
    session_id: str
    boot_id: str
    phase: str = Phase.EMPTY.value
    original: dict | None = None
    owner: dict | None = None
    read_index: int = 0
    pending_read_id: int | None = None
    quiesce_attempted: bool = False
    park_attempted: bool = False
    close_attempted: bool = False
    open_attempted: bool = False
    fault: str | None = None
    close_verified: bool = False


class StateStore:
    """Atomic, fsynced fixed-path state; no state path comes from request."""
    def __init__(self, root=STATE_ROOT):
        self.root=Path(root)
        self.root.mkdir(mode=0o700,parents=True,exist_ok=True)
        info=self.root.lstat()
        if not stat.S_ISDIR(info.st_mode) or info.st_uid!=os.geteuid() or info.st_mode & 0o077:
            raise ControlError('private_state_directory_required')
        self.lock_path=self.root/'control.lock'
        self.state_path=self.root/'active-session.json'
        self.started_path=self.root/'session-started.marker'
        self._locked_fd=None

    def _require_lock(self):
        if self._locked_fd is None:
            raise ControlError('control_lock_required')
        opened=os.fstat(self._locked_fd)
        named=os.stat(self.lock_path,follow_symlinks=False)
        if (not stat.S_ISREG(named.st_mode) or opened.st_nlink!=1
                or (opened.st_dev,opened.st_ino)!=(named.st_dev,named.st_ino)):
            raise ControlError('control_lock_replaced')

    def _started(self):
        try:
            fd=os.open(self.started_path,os.O_RDONLY|os.O_CLOEXEC|os.O_NOFOLLOW)
        except FileNotFoundError:
            return False
        try:
            info=os.fstat(fd)
            if (not stat.S_ISREG(info.st_mode) or info.st_nlink!=1
                    or info.st_uid!=os.geteuid() or info.st_mode & 0o077):
                raise ControlError('session_marker_invalid')
        finally:
            os.close(fd)
        return True

    def _mark_started(self):
        fd=os.open(self.started_path,os.O_CREAT|os.O_EXCL|os.O_WRONLY|
                   os.O_CLOEXEC|os.O_NOFOLLOW,0o600)
        try:
            if os.write(fd,b'consumed\n')!=len(b'consumed\n'):
                raise OSError('partial_session_marker_write')
            os.fsync(fd)
        finally:
            os.close(fd)
        dfd=os.open(self.root,os.O_RDONLY|os.O_DIRECTORY|os.O_CLOEXEC|os.O_NOFOLLOW)
        try:os.fsync(dfd)
        finally:os.close(dfd)

    def locked(self):
        return _StateLock(self)

    def load(self):
        self._require_lock()
        try:
            fd=os.open(self.state_path,os.O_RDONLY|os.O_CLOEXEC|os.O_NOFOLLOW)
        except FileNotFoundError:
            if self._started():
                raise ControlError('control_state_missing_after_session_started')
            return None
        try:
            info=os.fstat(fd)
            if (not stat.S_ISREG(info.st_mode) or info.st_nlink!=1
                    or info.st_uid!=os.geteuid() or info.st_mode & 0o077):
                raise ControlError('private_regular_control_state_required')
            raw=os.read(fd,MAX_LINE+1)
        finally:
            os.close(fd)
        if not raw or len(raw)>MAX_LINE or not raw.endswith(b'\n'):
            raise ControlError('control_state_missing_truncated_or_oversized')
        row=json.loads(raw)
        if not isinstance(row,dict) or row.get('protocol')!=PROTOCOL:
            raise ControlError('control_state_invalid')
        return SessionState(**row)

    def save(self,state):
        self._require_lock()
        if not self._started():
            self._mark_started()
        payload=(json.dumps(asdict(state),sort_keys=True,separators=(',',':'),allow_nan=False)+'\n').encode()
        fd,tmp=tempfile.mkstemp(prefix='.state-',dir=self.root)
        try:
            os.fchmod(fd,0o600)
            if os.write(fd,payload)!=len(payload): raise OSError('partial control state write')
            os.fsync(fd)
        except BaseException:
            os.close(fd)
            try:os.unlink(tmp)
            except FileNotFoundError:pass
            raise
        else:os.close(fd)
        os.replace(tmp,self.state_path)
        dfd=os.open(self.root,os.O_RDONLY|os.O_DIRECTORY|os.O_CLOEXEC|os.O_NOFOLLOW)
        try:os.fsync(dfd)
        finally:os.close(dfd)


class _StateLock:
    def __init__(self,store):self.store=store;self.fd=None
    def __enter__(self):
        self.fd=os.open(self.store.lock_path,os.O_CREAT|os.O_RDWR|os.O_CLOEXEC|os.O_NOFOLLOW,0o600)
        try:
            info=os.fstat(self.fd)
            if (not stat.S_ISREG(info.st_mode) or info.st_nlink!=1
                    or info.st_uid!=os.geteuid() or info.st_mode & 0o077):
                raise ControlError('private_control_lock_required')
            fcntl.flock(self.fd,fcntl.LOCK_EX)
            self.store._locked_fd=self.fd
            self.store._require_lock()
            return self
        except BaseException:
            self.store._locked_fd=None
            os.close(self.fd);self.fd=None
            raise
    def __exit__(self,*exc):
        if self.fd is not None:
            self.store._locked_fd=None
            fcntl.flock(self.fd,fcntl.LOCK_UN);os.close(self.fd);self.fd=None


class StaticControlHelper:
    ACTIONS={
        'verify_target','observe_original_owner','quiesce_original_and_upstream',
        'verify_global_fd_clear','launch_external_parked','authorize_external_open',
        'observe_external_owner','read_position_once','close_external_and_verify',
    }
    def __init__(self,ops,*,store=None,synthetic=False):
        # Local fake rehearsal is the only executable helper. The fake tool
        # module must already have been explicitly imported by an offline test;
        # no fake-tool dependency enters the isolated source-review archive.
        # Python class identity is NOT live authentication.
        fake=sys.modules.get('arm_visual_servo_external.tools.fake.fake_remote_control_chain')
        if (synthetic is not True or fake is None
                or type(ops) is not getattr(fake,'FakeHostOps',None)
                or type(ops.owner) is not getattr(fake,'FakeSocketOwner',None)):
            raise ControlError('HOLD: authenticated_live_host_ops_not_implemented')
        self.ops=ops;self.store=store or StateStore();self.synthetic=True

    @staticmethod
    def _validate_request(request):
        if not isinstance(request,dict):raise ControlError('request_not_object')
        if request.get('protocol')!=PROTOCOL:raise ControlError('protocol_mismatch')
        for key in ('authorization_id','session_id'):
            value=request.get(key)
            if not isinstance(value,str) or not value.strip() or value.startswith('PENDING_'):
                raise ControlError(key+'_invalid')
        if request.get('device_path')!=DEVICE:raise ControlError('device_path_mismatch')
        if request.get('mode')!='static_read_only':raise ControlError('mode_mismatch')
        action=request.get('action')
        if action not in StaticControlHelper.ACTIONS:raise ControlError('action_forbidden')
        allowed={'protocol','authorization_id','session_id','device_path','mode','action'}
        allowed |= ({'config_path'} if action=='verify_target' else
                    {'servo_id','sequence'} if action=='read_position_once' else set())
        if set(request)-allowed:raise ControlError('unexpected_request_fields')
        if action=='verify_target' and request.get('config_path')!='/ws/docs/真机/tmp/commands/command_config.py':
            raise ControlError('config_path_invalid')
        return action

    def handle(self,request):
        try:
            action=self._validate_request(request)
            with self.store.locked():
                state=self.store.load()
                if action=='verify_target':
                    if state is not None:
                        raise ControlError('session_already_started_no_replay')
                    proof=self.ops.verify_target()
                    self._require(proof,'target_verified')
                    if proof['target_verified'] is not True:
                        raise ControlError('target_not_verified')
                    state=SessionState(PROTOCOL,request['authorization_id'],request['session_id'],
                                       self._field(proof,'boot_id'),Phase.TARGET_VERIFIED.value)
                    self.store.save(state)
                    return self._ok(action,request,target_verified=True,boot_id=state.boot_id)
                if state is None:raise ControlError('session_not_started')
                if state.fault and action!='close_external_and_verify':
                    raise ControlError('session_fault_latched:'+state.fault)
                if (state.authorization_id!=request['authorization_id'] or
                        state.session_id!=request['session_id']):raise ControlError('session_binding_mismatch')
                result=self._dispatch(action,request,state)
                self.store.save(state)
                return {'protocol':PROTOCOL,'ok':True,'synthetic':self.synthetic,
                        'authorization_id':state.authorization_id,'session_id':state.session_id,
                        **result}
        except BaseException as exc:
            self._latch_fault(request,exc)
            return {'protocol':PROTOCOL,'ok':False,'fault':type(exc).__name__+':'+str(exc),
                    'synthetic':self.synthetic,'auto_resume':False,'retry_allowed':False}

    def _dispatch(self,action,request,state):
        if action=='observe_original_owner':
            self._expect(state,Phase.TARGET_VERIFIED)
            proof=self.ops.observe_original_owner(DEVICE,state.boot_id)
            self._require(proof,'identity_valid','original_owner','upstream')
            if (not isinstance(proof,dict) or proof.get('identity_valid') is not True
                    or not isinstance(proof.get('upstream'),list)):
                raise ControlError('original_identity_invalid')
            self._validate_identity(proof['original_owner'],state.boot_id)
            for item in proof['upstream']:
                self._validate_identity(item,state.boot_id)
            state.original={'owner':proof['original_owner'],'upstream':proof['upstream']}
            state.phase=Phase.ORIGINAL_OBSERVED.value
            return {'identity_valid':True,'identity':proof['original_owner'],
                    'upstream':proof['upstream'],'phase':state.phase}
        if action=='quiesce_original_and_upstream':
            self._expect(state,Phase.ORIGINAL_OBSERVED)
            if state.quiesce_attempted:
                raise ControlError('quiesce_already_attempted_no_retry')
            state.quiesce_attempted=True
            self.store.save(state)
            proof=self.ops.quiesce_original_and_upstream(state.original)
            self._require(proof,'quiesced','respawn_absent')
            if proof['quiesced'] is not True or proof['respawn_absent'] is not True:
                raise ControlError('original_quiesce_or_respawn_check_failed')
            state.phase=Phase.QUIESCED.value
            return {'quiesced':True,'respawn_absent':True,'phase':state.phase}
        if action=='verify_global_fd_clear':
            if state.phase not in (Phase.QUIESCED.value,Phase.PORT_RELEASED.value):
                raise ControlError('fd_scan_out_of_order')
            proof=self.ops.verify_global_fd_clear(DEVICE,state.boot_id)
            self._require(proof,'scan_complete','owners','observation_is_atomic')
            if proof['scan_complete'] is not True or proof['owners']!=[]:
                raise ControlError('device_fd_not_clear_or_scan_incomplete')
            if proof['observation_is_atomic'] is not False:
                raise ControlError('fd_scan_overclaim')
            state.phase=Phase.PORT_RELEASED.value
            return {'scan_complete':True,'owners':[],'phase':state.phase}
        if action=='launch_external_parked':
            self._expect(state,Phase.PORT_RELEASED)
            if state.park_attempted:
                raise ControlError('park_already_attempted_no_retry')
            state.park_attempted=True
            self.store.save(state)
            proof=self.ops.launch_external_parked(state.session_id)
            self._require(proof,'parked','fd_open','identity')
            if proof['parked'] is not True or proof['fd_open'] is not False:
                raise ControlError('owner_not_parked_without_fd')
            self._validate_identity(proof['identity'],state.boot_id)
            state.owner=proof['identity'];state.phase=Phase.OWNER_PARKED.value
            return {'parked':True,'fd_open':False,'identity':state.owner,'phase':state.phase}
        if action=='authorize_external_open':
            self._expect(state,Phase.OWNER_PARKED)
            proof=self.ops.verify_parked_instance(state.owner,state.boot_id)
            self._require(proof,'same_instance','fd_open')
            if proof['same_instance'] is not True or proof['fd_open'] is not False:
                raise ControlError('parked_owner_identity_or_fd_changed')
            fd=self.ops.verify_global_fd_clear(DEVICE,state.boot_id)
            self._require(fd,'scan_complete','owners','observation_is_atomic')
            if fd['scan_complete'] is not True or fd['owners']!=[] or fd['observation_is_atomic'] is not False:
                raise ControlError('preopen_fd_recheck_failed')
            # Attempt marker persisted before Owner receives OPEN.
            state.open_attempted=True;state.phase=Phase.OPEN_AUTHORIZED.value;self.store.save(state)
            opened=self.ops.open_owner_once(state.owner,state.authorization_id,state.session_id)
            self._require(opened,'opened','identity')
            if opened['opened'] is not True:raise ControlError('owner_open_failed')
            self._validate_identity(opened['identity'],state.boot_id)
            if opened['identity']!=state.owner:raise ControlError('owner_identity_changed_after_open')
            state.phase=Phase.OWNER_OPEN.value
            return {'open_authorized':True,'phase':state.phase}
        if action=='observe_external_owner':
            self._expect(state,Phase.OWNER_OPEN)
            proof=self.ops.observe_external_owner(DEVICE,state.owner,state.boot_id)
            self._require(proof,'owner_count','owner_session','identity_valid')
            if not isinstance(proof,dict) or proof.get('owner_count')!=1 or proof.get('owner_session')!=state.session_id or proof.get('identity_valid') is not True:
                raise ControlError('external_owner_not_unique_or_unbound')
            return {'owner_count':1,'owner_session':state.session_id,'phase':state.phase}
        if action=='read_position_once':
            self._expect(state,Phase.OWNER_OPEN)
            sequence=request.get('sequence');sid=request.get('servo_id')
            if type(sequence) is not int or sequence!=state.read_index+1 or sequence>6 or sid!=READ_ORDER[sequence-1]:
                raise ControlError('read_order_or_sequence_invalid')
            if state.pending_read_id is not None:
                raise ControlError('prior_read_outcome_missing_no_next_permit')
            # Persist attempt before sending to Owner socket. If result logging
            # fails, the same axis cannot be issued again in this session.
            state.pending_read_id=sid
            self.store.save(state)
            proof=self.ops.read_position_once(state.owner,sid,sequence,state.session_id)
            self._require(proof,'servo_id','position','status','source','synthetic',
                          'wire_id_command_matched','target_cache_used','automatic_retry_allowed')
            if (proof['servo_id']!=sid or type(proof['position']) is not int or not 0<=proof['position']<=1000
                    or proof['status']!='matching_reply_received'
                    or proof['source']!=('synthetic_simulated_reply' if self.synthetic else 'matching_hardware_reply')
                    or proof['synthetic'] is not self.synthetic or proof['wire_id_command_matched'] is not True
                    or proof['target_cache_used'] is not False or proof['automatic_retry_allowed'] is not False):
                raise ControlError('hardware_reply_validation_failed')
            state.read_index+=1
            state.pending_read_id=None
            if state.read_index==6:state.phase=Phase.READS_COMPLETE.value
            return {**proof,'sequence':sequence,'phase':state.phase}
        if action=='close_external_and_verify':
            if not state.open_attempted:raise ControlError('close_without_open_attempt')
            if state.close_attempted:raise ControlError('close_already_attempted_manual_inspection')
            state.close_attempted=True
            self.store.save(state)
            proof=self.ops.close_owner_and_verify(state.owner,DEVICE,state.boot_id)
            self._require(proof,'thread_exited','fd_clear','process_exited')
            if proof['thread_exited'] is not True or proof['fd_clear'] is not True or proof['process_exited'] is not True:
                raise ControlError('owner_close_release_unverified')
            state.close_verified=True
            self.store.save(state)
            if state.read_index!=6 or state.fault is not None or state.pending_read_id is not None:
                raise ControlError('incomplete_six_read_sequence')
            state.phase=Phase.CLOSED.value
            return {'thread_exited':True,'fd_clear':True,'process_exited':True,'phase':state.phase}
        raise ControlError('unimplemented_action')

    def _latch_fault(self,request,exc):
        if not isinstance(request,dict):
            return
        try:
            with self.store.locked():
                state=self.store.load()
                if state is not None:
                    if (request.get('authorization_id')==state.authorization_id and
                            request.get('session_id')==state.session_id):
                        state.phase=Phase.HOLD.value
                        state.fault=state.fault or type(exc).__name__+':'+str(exc)
                        self.store.save(state)
        except BaseException:
            pass

    @staticmethod
    def _require(value,*keys):
        if not isinstance(value,dict) or any(key not in value for key in keys):
            raise ControlError('evidence_missing:'+','.join(keys))

    @staticmethod
    def _field(value,key):
        if not isinstance(value,dict) or not isinstance(value.get(key),str) or not value[key]:
            raise ControlError('evidence_invalid:'+key)
        return value[key]

    @staticmethod
    def _expect(state,phase):
        if state.phase!=phase.value:raise ControlError('phase_mismatch_expected_'+phase.value)

    @staticmethod
    def _validate_identity(identity,boot_id):
        keys=('pid','start_ticks','boot_id','argv_sha256','module_sha256','exe_sha256')
        if not isinstance(identity,dict) or any(k not in identity for k in keys):
            raise ControlError('process_identity_incomplete')
        if (type(identity['pid']) is not int or identity['pid']<=0 or
                type(identity['start_ticks']) is not int or identity['start_ticks']<=0 or
                identity['boot_id']!=boot_id or
                any(not isinstance(identity[k],str) or len(identity[k])!=64 or
                    any(c not in '0123456789abcdef' for c in identity[k])
                    for k in ('argv_sha256','module_sha256','exe_sha256'))):
            raise ControlError('process_identity_invalid')

    def _ok(self,action,request,**fields):
        return {'protocol':PROTOCOL,'ok':True,'action':action,
                'authorization_id':request['authorization_id'],
                'session_id':request['session_id'],'synthetic':self.synthetic,**fields}


def read_request(stream):
    raw=stream.readline(MAX_LINE+1)
    if not raw or len(raw)>MAX_LINE or not raw.endswith(b'\n'):
        raise ControlError('request_missing_or_oversized')
    row=json.loads(raw)
    if not isinstance(row,dict):raise ControlError('request_not_object')
    return row


def main():
    """Production CLI intentionally unavailable until host adapter is installed."""
    raise SystemExit('HOLD: host Docker/proc RemoteOps provider not installed')


__all__=['ControlError','Phase','PROTOCOL','READ_ORDER','SessionState',
         'StateStore','StaticControlHelper','read_request','main']
