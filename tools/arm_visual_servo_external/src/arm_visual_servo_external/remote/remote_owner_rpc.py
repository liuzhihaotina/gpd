"""Fixed Unix-socket RPC helper, deployed under /tmp in the container.

Reads one bounded JSON request from stdin and forwards it to the parked static
Owner process. No shell commands, device access, ROS, serial imports, or process
signals. The helper path and socket path are fixed deployment constants.
"""
import json
import sys

from arm_visual_servo_external.remote.owner_socket_rpc import call_owner, MAX_REQUEST
from arm_visual_servo_external.remote.remote_control_helper import read_request


def main():
    request=read_request(sys.stdin.buffer)
    row=call_owner(request)
    sys.stdout.write(json.dumps(row,sort_keys=True,separators=(',',':'))+'\n')

if __name__=='__main__':
    try:main()
    except BaseException as exc:
        # Stable error only; never print request, target, or environment.
        sys.stderr.write('REMOTE_OWNER_RPC_FAILED:'+type(exc).__name__+'\n')
        raise SystemExit(2)
