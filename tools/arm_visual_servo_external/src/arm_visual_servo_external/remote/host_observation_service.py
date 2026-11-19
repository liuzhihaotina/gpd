"""Long-lived synthetic read-only observation IPC; NEVER production HostOps.

Keeps a borrowed active SessionLedger lock and HostObservationLease/pidfd
across requests in an explicit local regular-file rehearsal. Unix SO_PEERCRED
+ private socket restrict local peers, but same-UID peers, source identity,
respawn prevention, physical serial exclusion and loaded module identity are
NOT authenticated. No CLI, socket bootstrap for hardware, signals, serial
open, SDK, Docker, or SSH here. Real /dev/rrc leases are rejected.

The service never grants an OPEN permit. It has no quiesce/launch/open/read
methods. A separately reviewed supervisor with real exclusion is still needed.
"""
import json
import os
from pathlib import Path
import socket
import stat
import struct
import time

from arm_visual_servo_external.remote.host_observation_lease import HostObservationLease

MAX_LINE = 4096


class ObservationIPCError(RuntimeError):
    pass


class ReadOnlyObservationService:
    """Single-use socket server for one already-active, locked ledger lease."""
    def __init__(self, *, lease: HostObservationLease, socket_path, peer_uid=None,
                 lifetime_s=30):
        if (type(lease) is not HostObservationLease or lease.closed or lease.fault
                or lease.test_regular_file is not True or lease.device == '/dev/rrc'):
            raise ObservationIPCError('synthetic_regular_file_lease_required')
        lease._ledger_check()
        root=Path(socket_path).parent
        info=root.lstat()
        if (not stat.S_ISDIR(info.st_mode) or info.st_uid!=os.geteuid()
                or info.st_mode & 0o077):
            raise ObservationIPCError('private_socket_directory_required')
        if peer_uid is None:peer_uid=os.geteuid()
        if type(peer_uid) is not int or peer_uid!=os.geteuid():
            raise ObservationIPCError('same_euid_peer_required')
        if (type(lifetime_s) not in (int,float) or not 0 < lifetime_s <= 30):
            raise ObservationIPCError('bounded_observation_lifetime_required')
        self.lease=lease
        self.socket_path=Path(socket_path)
        self.peer_uid=peer_uid
        self.lifetime_s=lifetime_s
        self._used=False
        self._stopping=False

    def _response(self, action, **fields):
        return {'schema':'host-readonly-observation-ipc-v1','status':'HOLD',
                'action':action,'open_allowed':False,'quiesce_allowed':False,
                'static_read_allowed':False,'motion_authorized':False,
                'synthetic':self.lease.test_regular_file,**fields}

    def handle(self, request):
        """Only observations; no PID, path, or control operation from peer."""
        if not isinstance(request,dict) or set(request)!={'action','session_id','authorization_id'}:
            raise ObservationIPCError('fixed_observation_request_required')
        if (request['session_id']!=self.lease.session_id
                or request['authorization_id']!=self.lease.authorization_id):
            raise ObservationIPCError('ledger_session_binding_mismatch')
        action=request['action']
        self.lease._ledger_check()
        if action=='status':
            report=(self.lease.revalidate() if self.lease.pin is not None
                    else self.lease.report())
            return self._response(action,lease=report)
        if action=='bind_original':
            if self.lease.pin is not None:raise ObservationIPCError('original_already_bound_no_retry')
            observed=self.lease._scan()
            owners=observed['fd_audit'].get('owners')
            if not isinstance(owners,list) or len(owners)!=1:
                raise ObservationIPCError('exactly_one_observed_holder_required')
            result=self.lease.bind_original(owners[0]['pid'])
            return self._response(action,lease=result)
        if action=='revalidate':
            return self._response(action,lease=self.lease.revalidate())
        if action=='observe_release':
            return self._response(action,evidence=self.lease.observe_original_exit_and_fd_release())
        if action=='shutdown':
            self._stopping=True
            return self._response(action,closed=True)
        raise ObservationIPCError('observation_action_forbidden')

    def _peer_uid(self,conn):
        creds=conn.getsockopt(socket.SOL_SOCKET,socket.SO_PEERCRED,struct.calcsize('3i'))
        if len(creds)!=struct.calcsize('3i'):
            raise ObservationIPCError('peer_credentials_unavailable')
        pid,uid,gid=struct.unpack('3i',creds)
        if pid<=0 or uid!=self.peer_uid:
            raise ObservationIPCError('peer_uid_mismatch')

    def serve(self, *, ready=None):
        """Explicit, bounded local socket loop; never begins a new ledger."""
        if self._used:raise ObservationIPCError('service_single_use_no_restart')
        self._used=True
        if self.socket_path.exists() or self.socket_path.is_symlink():
            raise ObservationIPCError('existing_socket_never_unlinked')
        server=socket.socket(socket.AF_UNIX,socket.SOCK_STREAM)
        bound=False
        socket_identity=None
        try:
            server.bind(str(self.socket_path));bound=True
            socket_identity=self.socket_path.lstat()
            if not stat.S_ISSOCK(socket_identity.st_mode):
                raise ObservationIPCError('bound_socket_not_a_socket')
            os.chmod(self.socket_path,0o600)
            server.listen(1)
            deadline=time.monotonic()+self.lifetime_s
            if ready is not None:ready.set()
            while not self._stopping:
                remaining=deadline-time.monotonic()
                if remaining<=0:
                    self.lease.fault=self.lease.fault or 'observation_ipc_lifetime_expired'
                    break
                server.settimeout(min(remaining,1.))
                try:conn,_=server.accept()
                except socket.timeout:continue
                with conn:
                    try:
                        conn.settimeout(3)
                        self._peer_uid(conn)
                        with conn.makefile('rb') as stream:
                            raw=stream.readline(MAX_LINE+1)
                        if not raw or len(raw)>MAX_LINE or not raw.endswith(b'\n'):
                            raise ObservationIPCError('request_missing_or_oversized')
                        request=json.loads(raw)
                        result=self.handle(request)
                    except BaseException as exc:
                        result=self._response('invalid',fault=type(exc).__name__+':'+str(exc))
                        # Unexpected exceptions are also terminal; no retry.
                        self.lease.fault=self.lease.fault or type(exc).__name__+':'+str(exc)
                        self._stopping=True
                    encoded=(json.dumps(result,sort_keys=True,separators=(',',':'),allow_nan=False)+'\n').encode()
                    try:conn.sendall(encoded)
                    except OSError as exc:
                        self.lease.fault=self.lease.fault or 'response_delivery_uncertain:'+type(exc).__name__
                        self._stopping=True
        finally:
            server.close()
            if bound:
                try:
                    current=self.socket_path.lstat()
                    if (stat.S_ISSOCK(current.st_mode) and
                            (current.st_dev,current.st_ino)==
                            (socket_identity.st_dev,socket_identity.st_ino)):
                        self.socket_path.unlink()
                except FileNotFoundError:pass
            self.lease.close()


__all__=['MAX_LINE','ObservationIPCError','ReadOnlyObservationService']
