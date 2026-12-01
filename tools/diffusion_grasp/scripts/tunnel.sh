#!/usr/bin/env bash
# (Re)open the tunnel to the cloud policy server: localhost:18000 -> <cloud>:8000.
#
#   ./scripts/tunnel.sh            open it (kill a stale listener first)
#   ./scripts/tunnel.sh --watch    stay in the foreground and reopen it when it dies
#
# Frees a stale listener first: a dead ssh can keep the port bound while forwarding nothing,
# which shows up as "timed out while waiting for handshake response" on the client.
set -uo pipefail

PORT="${PORT:-18000}"
SRV_FILE="$(dirname "$0")/../data/server.txt"     # 唯一来源："host port"
if [ -f "$SRV_FILE" ]; then
  read -r SRV_HOST SRV_PORT < "$SRV_FILE"
fi
TARGET="${TARGET:-root@${SRV_HOST:-connect.bjb2.seetacloud.com}}"
SSH_PORT="${SSH_PORT:-${SRV_PORT:-39895}}"
REMOTE="${REMOTE:-127.0.0.1:8000}"

# A half-open socket is the usual "ConnectionClosedError: no close frame received or sent":
# ssh keeps the fd open and the client blocks until the socket timeout. 30x3 = up to 90 s of
# that; 10x2 = ~20 s. TCPKeepAlive also keeps the laptop-side NAT entry warm.
# 10s×2 = 20 秒就被判死，摆物体时的一次网络抖动就把隧道掐了（2026-12-01 在 A/B 中途发生）
# 15s×6 = 90 秒容忍，足够覆盖换位摆块/走神
SSH_OPTS=(-o ExitOnForwardFailure=yes -o TCPKeepAlive=yes -o ServerAliveInterval=15
          -o ServerAliveCountMax=6 -o ConnectTimeout=10)

probe() {
  python3 - "$PORT" <<'EOF'
import socket, sys
s = socket.socket(); s.settimeout(2)
sys.exit(0 if s.connect_ex(('127.0.0.1', int(sys.argv[1]))) == 0 else 1)
EOF
}

free_port() {
  python3 - "$PORT" <<'EOF'
import glob, os, sys
port = int(sys.argv[1])
killed = []
for f in ('/proc/net/tcp', '/proc/net/tcp6'):
    try:
        lines = open(f).read().splitlines()[1:]
    except FileNotFoundError:
        continue
    for line in lines:
        p = line.split()
        if len(p) < 10 or p[3] != '0A':
            continue
        if int(p[1].split(':')[1], 16) != port:
            continue
        inode = p[9]
        for fd in glob.glob('/proc/[0-9]*/fd/*'):
            try:
                if os.readlink(fd) == f'socket:[{inode}]':
                    pid = int(fd.split('/')[2])
                    if pid not in killed:
                        os.kill(pid, 15); killed.append(pid)
            except OSError:
                pass
print('freed', killed or 'nothing')
EOF
}

open_tunnel() {
  free_port
  sleep 1
  ssh -f -N "${SSH_OPTS[@]}" -L "$PORT:$REMOTE" -p "$SSH_PORT" "$TARGET"
  local rc=$?
  if [ "$rc" = 0 ] && probe; then
    echo "tunnel up: ${PORT} -> ${REMOTE}"
    return 0
  fi
  echo "tunnel failed (ssh rc=$rc)"
  return 1
}

open_tunnel || exit 1

if [ "${1:-}" = "--watch" ]; then
  echo "supervising ${PORT} -> ${REMOTE}（Ctrl-C 退出）"
  down=0
  while :; do
    sleep 3
    if probe; then
      down=0
      continue
    fi
    down=$((down + 1))
    echo "$(date +%H:%M:%S) 隧道断了（连续 ${down} 次探测失败），重开…"
    if open_tunnel; then
      down=0
    fi
  done
fi
