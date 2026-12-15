#!/usr/bin/env python3
"""Host-side channel to the resident step server, one persistent ssh session.

Problem it solves
-----------------
The old path paid an ssh handshake + docker exec + fresh Python import on every
single reading: `grip_sensor.read_axes()` measured **2.98 s**, so the control
loop ran at 0.33 Hz and the Pi's sshd eventually gave up under the connection
churn.  Here the ssh session is opened ONCE; each request is one JSON line on
stdin and one JSON line back on stdout, so the cost falls to servo travel plus
one hardware read.

Usage as a library
------------------
    from step_client import StepChannel
    with StepChannel() as ch:
        print(ch.call({'cmd': 'state'}))
        print(ch.call({'cmd': 'features'}))
        ch.call({'cmd': 'apply', 'deltas': {'6': 10}})

Usage from the shell
--------------------
    python3 scripts/step_client.py kill     # clear a leftover server / its lock
    python3 scripts/step_client.py ping
    python3 scripts/step_client.py bench --count 20
"""
from __future__ import annotations

import argparse
import base64
import json
import os
import queue
import shlex
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
WS = HERE.parents[2]
CAPTURE_MODULE = WS / 'tools/arm_visual_servo_external/src/human_direct/capture_red_block_rgb.py'
SERVER = HERE / 'resident_step_server.py'
CONFIG = Path('/ws/docs/真机/tmp/commands/command_config.py')

CONTAINER = 'ArmPiUltra'
REMOTE_USER = 'ubuntu'
REMOTE_DIR = '/tmp/hil_step'
SETUP = 'export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-100}; source /home/ubuntu/ros2_ws/install/setup.zsh'


def load_connection():
    sys.path.insert(0, str(CONFIG.parent))
    import command_config as cfg  # noqa: WPS433 - deliberate lazy import
    return cfg.ROBOT_SSH_TARGET, cfg.ARM_SSH_PASSWORD


class ChannelError(RuntimeError):
    pass


class StepChannel:
    """One ssh process, line-delimited JSON both ways."""

    def __init__(self, *, extra_env='', start_timeout_s=25.0, verbose=False):
        target, password = load_connection()
        self.verbose = verbose
        payload = {}
        for source, name in ((SERVER, 'resident_step_server.py'),
                             (CAPTURE_MODULE, 'capture_red_block_rgb.py')):
            payload[name] = base64.b64encode(source.read_bytes()).decode()
        bootstrap = [
            f'mkdir -p {REMOTE_DIR}',
            'printf %s ' + shlex.quote(payload['resident_step_server.py'])
            + f' | base64 -d > {REMOTE_DIR}/resident_step_server.py',
            'printf %s ' + shlex.quote(payload['capture_red_block_rgb.py'])
            + f' | base64 -d > {REMOTE_DIR}/capture_red_block_rgb.py',
            f'cd {REMOTE_DIR}',
            f'{extra_env} python3 -u resident_step_server.py',
        ]
        inner = SETUP + '; ' + ' && '.join(bootstrap[:-2]) + ' && ' + bootstrap[-2] + ' && ' + bootstrap[-1]
        argv = [
            shutil.which('sshpass'), '-e', shutil.which('ssh'), '-T',
            '-o', 'StrictHostKeyChecking=accept-new',
            '-o', 'BatchMode=no',
            '-o', 'ServerAliveInterval=15',
            '-o', 'ServerAliveCountMax=4',
            target,
            f'docker exec -i -u {REMOTE_USER} -w /home/ubuntu {CONTAINER} /bin/zsh -lc '
            + shlex.quote(inner),
        ]
        env = dict(os.environ, SSHPASS=password)
        self.started = time.monotonic()
        self.proc = subprocess.Popen(argv, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=subprocess.PIPE, text=True, bufsize=1, env=env)
        self.lines = queue.Queue()
        self.errors = []
        threading.Thread(target=self._pump_stdout, daemon=True).start()
        threading.Thread(target=self._pump_stderr, daemon=True).start()
        ready = self._await(prefix=None, timeout_s=start_timeout_s)
        if not (ready and ready.get('status') == 'READY'):
            tail = ' | '.join(self.errors[-3:])[:400]
            self.close()
            raise ChannelError(f'server_not_ready: {ready} {tail}')

    def _pump_stdout(self):
        for line in self.proc.stdout:
            line = line.strip()
            if not line:
                continue
            try:
                self.lines.put(json.loads(line))
            except json.JSONDecodeError:
                self.errors.append('nonjson:' + line[:160])

    def _pump_stderr(self):
        for line in self.proc.stderr:
            line = line.strip()
            if line:
                self.errors.append(line[-300:])

    def _await(self, *, prefix=None, timeout_s=20.0):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            try:
                return self.lines.get(timeout=max(0.02, deadline - time.monotonic()))
            except queue.Empty:
                if self.proc.poll() is not None:
                    return None
        return None

    def call(self, request, *, timeout_s=30.0):
        if self.proc.poll() is not None:
            raise ChannelError('ssh_session_dead: ' + ' | '.join(self.errors[-2:])[:300])
        payload = json.dumps(request, ensure_ascii=False)
        if self.verbose:
            print('>>', payload, file=sys.stderr)
        self.proc.stdin.write(payload + '\n')
        self.proc.stdin.flush()
        reply = self._await(timeout_s=timeout_s)
        if reply is None:
            raise ChannelError('no_reply:' + payload[:120])
        if self.verbose:
            print('<<', json.dumps(reply, ensure_ascii=False)[:400], file=sys.stderr)
        return reply

    def close(self):
        try:
            if self.proc.poll() is None:
                self.proc.stdin.write('{"cmd":"quit"}\n')
                self.proc.stdin.flush()
                time.sleep(0.2)
        except Exception:
            pass
        try:
            self.proc.terminate()
            self.proc.wait(timeout=5)
        except Exception:
            try:
                self.proc.kill()
            except Exception:
                pass

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


def bench(count=20):
    with StepChannel(verbose=False) as ch:
        rows = {'state': [], 'features': [], 'apply': []}
        for _ in range(count):
            started = time.monotonic()
            ch.call({'cmd': 'state'})
            rows['state'].append(time.monotonic() - started)
        for _ in range(count):
            started = time.monotonic()
            ch.call({'cmd': 'features'})
            rows['features'].append(time.monotonic() - started)
        def stats(values):
            values = sorted(values)
            return {'n': len(values), 'mean_s': round(sum(values) / len(values), 4),
                    'p50_s': round(values[len(values) // 2], 4),
                    'max_s': round(values[-1], 4)}
        return {name: stats(v) for name, v in rows.items() if v}


def kill_stale(verbose=True):
    """Kill a leftover resident server inside the container (it holds /tmp/servo_delta_move.lock).

    Every StepChannel now spawns its own server, so one that outlived a Ctrl-C / crashed
    run blocks the next one with `another_instance_running`.
    """
    target, password = load_connection()
    inner = (f'docker exec -u {REMOTE_USER} {CONTAINER} /bin/zsh -lc '
             + shlex.quote('pkill -f resident_step_server.py; sleep 0.3; '
                           'pgrep -af resident_step_server.py || echo no_server'))
    argv = [shutil.which('sshpass'), '-e', shutil.which('ssh'), '-T',
            '-o', 'StrictHostKeyChecking=accept-new', target, inner]
    proc = subprocess.run(argv, env=dict(os.environ, SSHPASS=password),
                          capture_output=True, text=True, timeout=30)
    out = (proc.stdout or '').strip()
    err = (proc.stderr or '').strip()
    if verbose:
        print(f'kill_stale: rc={proc.returncode} out={out or "-"} '
              + (f'err={err[:200]}' if err else ''))
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('command', nargs='?', default='ping')
    parser.add_argument('--count', type=int, default=20)
    parser.add_argument('--deltas', default='')
    args = parser.parse_args(argv)
    if args.command == 'kill':
        kill_stale()
        return 0
    if args.command == 'bench':
        print(json.dumps(bench(args.count), indent=1))
        return 0
    # CLI 每次调用都新起一个 ssh 会话；连续调用时 sshd 偶尔 reset 连接
    # （kex_exchange_identification）或旧 server 还没放锁（another_instance_running）。
    # 这两种都是瞬时的：重试 3 次，间隔 1s（2026-12-15 加）。
    ch = None
    last = None
    for attempt in range(3):
        try:
            ch = StepChannel(verbose=True)
            ch.__enter__()
            break
        except Exception as exc:                                # noqa: BLE001
            last = exc
            time.sleep(1.0)
    if ch is None:
        raise SystemExit(f'step_client: 起不来通道（重试 3 次）：{last}')
    with ch:
        if args.command == 'ping':
            print(json.dumps(ch.call({'cmd': 'ping'})))
        elif args.command == 'state':
            print(json.dumps(ch.call({'cmd': 'state'}), indent=1))
        elif args.command == 'features':
            print(json.dumps(ch.call({'cmd': 'features'}), indent=1))
        elif args.command == 'apply':
            deltas = {}
            for pair in args.deltas.split(','):
                if pair.strip():
                    sid, value = pair.split(':')
                    deltas[sid.strip()] = int(value)
            print(json.dumps(ch.call({'cmd': 'apply', 'deltas': deltas}), indent=1))
        else:
            print(json.dumps(ch.call({'cmd': args.command}), indent=1))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
