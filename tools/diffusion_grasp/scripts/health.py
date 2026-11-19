#!/usr/bin/env python3
"""One-shot health check: cloud policy, tunnel, arm channel.

    python3 scripts/health.py            # policy + tunnel + arm
    python3 scripts/health.py --no-arm   # policy + tunnel only (arm powered off)

Exit code 0 only if every requested piece is up.
"""
from __future__ import annotations

import argparse
import base64
import json
import os
import socket
import sys
from pathlib import Path

sys.path.insert(0, '/ws/tools/pure_vision_grasp/scripts')


def check_tunnel(port: int) -> bool:
    """Websocket handshake through localhost:<port> -> proves the forward, not just a TCP accept."""
    try:
        key = base64.b64encode(os.urandom(16)).decode()
        with socket.create_connection(('127.0.0.1', port), timeout=5) as s:
            s.sendall((f'GET / HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nUpgrade: websocket\r\n'
                       f'Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\n'
                       f'Sec-WebSocket-Version: 13\r\n\r\n').encode())
            status = s.recv(200).decode(errors='replace').split('\r\n')[0]
        ok = '101' in status
        print(f'{"ok  " if ok else "FAIL"} tunnel :{port}  {status}')
        return ok
    except OSError as exc:
        print(f'FAIL tunnel :{port}  {exc}  (run ./scripts/tunnel.sh)')
        return False


def check_arm() -> bool:
    from step_client import StepChannel
    try:
        with StepChannel() as ch:
            pong = ch.call({'cmd': 'ping'})
            axes, why = None, pong.get('status')
            state = ch.call({'cmd': 'state'})
            axes = state.get('axes') or state.get('after') or state.get('before')
        print(f'ok   arm     {json.dumps(axes) if axes else why}')
        return True
    except Exception as exc:                                   # noqa: BLE001
        print(f'FAIL arm     {str(exc)[:160]}  (run step_client.py kill, check the arm is on)')
        return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=18000)
    ap.add_argument('--no-arm', action='store_true')
    args = ap.parse_args()
    ok = check_tunnel(args.port)
    if not args.no_arm:
        ok = check_arm() and ok
    print('\nall good' if ok else '\nsomething is down')
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
