"""One-shot bounded Owner Unix-socket RPC; no SSH/serial/device access."""
import json
import socket

MAX_REQUEST=65536
MAX_RESPONSE=65536
SOCKET_PATH='/tmp/aurora-static-owner.sock'


class OwnerRPCError(RuntimeError):
    pass


def call_owner(request, *, socket_path=SOCKET_PATH, timeout_s=3.):
    if not isinstance(request,dict) or request.get('action') not in (
            'status','open','read_position_once','close'):
        raise OwnerRPCError('owner_action_forbidden')
    if type(timeout_s) not in (int,float) or not 0 < timeout_s <= 3:
        raise ValueError('owner_rpc_timeout_out_of_bound')
    raw=(json.dumps(request,sort_keys=True,separators=(',',':'),allow_nan=False)+'\n').encode()
    if len(raw)>MAX_REQUEST:raise OwnerRPCError('owner_request_oversized')
    try:
        with socket.socket(socket.AF_UNIX,socket.SOCK_STREAM) as client:
            client.settimeout(timeout_s)
            client.connect(str(socket_path))
            client.sendall(raw)
            with client.makefile('rb') as stream:
                reply=stream.readline(MAX_RESPONSE+1)
    except (OSError,TimeoutError) as exc:
        raise OwnerRPCError('owner_rpc_uncertain_no_retry') from exc
    if not reply or len(reply)>MAX_RESPONSE or not reply.endswith(b'\n'):
        raise OwnerRPCError('owner_reply_missing_or_oversized')
    try:row=json.loads(reply)
    except ValueError as exc:raise OwnerRPCError('owner_reply_invalid_json') from exc
    if not isinstance(row,dict):raise OwnerRPCError('owner_reply_not_object')
    return row


__all__=['OwnerRPCError','SOCKET_PATH','call_owner']
