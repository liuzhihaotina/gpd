#!/usr/bin/env python3
"""Host-side helper for resident_servo_node.py (runs on this workstation).

  deploy                 upload node + core to the container /tmp/resident_servo/
  launch                 start `serve` in the container (background, logs to node.log)
  status | stop | quit   forward to the node socket
  teach [--frames N]     record current block features as the goal
  start [--axes 6,5,3] [--execute --yes] [--param k=v ...]
  watch [--interval S]   poll status until the run finishes
  pull                   copy journal/goal/images back to data/tmp/resident_servo_<utc>/

One SSH round-trip per command; the control loop itself runs in the container.
Motion needs both --execute and --yes; otherwise start is a dry run.
"""
import argparse
import json
import shlex
import sys
import tarfile
import time
from io import BytesIO
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from capture_around_move import (CONTAINER, REMOTE_USER, load_target,  # noqa: E402
                                 ssh_run, upload)

REMOTE_DIR = '/tmp/resident_servo'
FILES = ('resident_servo_core.py', 'resident_servo_node.py')
DATA = Path('/ws/tools/arm_visual_servo_external/data/tmp')
ROS_SETUP = ('export ROS_DOMAIN_ID=100; set +u; '
             'source /opt/ros/humble/setup.zsh >/dev/null 2>&1; '
             'source /home/ubuntu/ros2_ws/install/setup.zsh >/dev/null 2>&1; ')


def container(target, password, script, timeout=30, ros=True):
    inner = (ROS_SETUP if ros else '') + script
    rc, out, err = ssh_run(target, password,
                           f'docker exec -u {REMOTE_USER} -w /home/ubuntu {CONTAINER} '
                           f'/bin/zsh -lc ' + shlex.quote(inner), timeout=timeout)
    return rc, out.decode('utf-8', 'replace'), err.decode('utf-8', 'replace')


def ctl(target, password, request, timeout=30):
    payload = shlex.quote(json.dumps(request))
    rc, out, err = container(target, password,
                             f'python3 {REMOTE_DIR}/resident_servo_node.py ctl {payload}',
                             timeout=timeout, ros=False)
    line = next((l for l in reversed(out.splitlines()) if l.startswith('{')), None)
    if rc != 0 or line is None:
        return {'ok': False, 'error': 'ctl_failed', 'rc': rc, 'tail': (out + err)[-400:]}
    return json.loads(line)


def parse_params(items):
    params = {}
    for item in items or []:
        key, _, raw = item.partition('=')
        if not key or not raw:
            raise SystemExit(f'bad --param {item!r}, use key=value')
        try:
            params[key] = json.loads(raw)
        except ValueError:
            params[key] = raw
    return params


def build_start_request(args):
    request = {'cmd': 'start', **parse_params(args.param)}
    if args.axes:
        request['axes'] = [int(a) for a in args.axes.split(',')]
    if args.goal:
        request['goal'] = json.loads(args.goal)
    if args.execute:
        if not args.yes:
            raise SystemExit('--execute needs --yes (physical arm motion)')
        request.update(execute=True, confirm='yes')
    return request


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('command', choices=('deploy', 'launch', 'status', 'stop', 'quit',
                                            'teach', 'start', 'watch', 'pull'))
    parser.add_argument('--axes', help='comma list from 3,4,5,6 (default node: 6,5,3)')
    parser.add_argument('--goal', help='JSON {"u":..,"v":..,"s":..}; default taught/built-in')
    parser.add_argument('--param', action='append', help='start override key=value (JSON value)')
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--yes', action='store_true')
    parser.add_argument('--frames', type=int, default=5)
    parser.add_argument('--interval', type=float, default=1.0)
    parser.add_argument('--timeout', type=float, default=120.0)
    args = parser.parse_args(argv)
    target, password = load_target()

    if args.command == 'deploy':
        rc, out, err = container(target, password, f'mkdir -p {REMOTE_DIR} && chmod 700 {REMOTE_DIR}',
                                 ros=False)
        if rc != 0:
            raise SystemExit('mkdir_failed ' + err[-300:])
        for name in FILES:
            upload(target, password, HERE / name, f'{REMOTE_DIR}/{name}')
        rc, out, err = container(target, password,
                                 f'cd {REMOTE_DIR} && python3 -c "import resident_servo_core" '
                                 f'&& sha256sum {" ".join(FILES)}', ros=False)
        print(json.dumps({'ok': rc == 0, 'remote': out.strip().splitlines(),
                          'error': err[-300:] if rc else None}, ensure_ascii=False, indent=2))
        return 0 if rc == 0 else 2
    if args.command == 'launch':
        script = (f'cd {REMOTE_DIR} && (nohup python3 resident_servo_node.py serve '
                  f'>> {REMOTE_DIR}/node.log 2>&1 &) ; sleep 4; '
                  f'python3 resident_servo_node.py ctl \'{{"cmd":"status"}}\' || tail -20 node.log')
        rc, out, err = container(target, password, script, timeout=40)
        print(out.strip() or err[-400:])
        return 0 if '"ok": true' in out else 2
    if args.command == 'pull':
        rc, out, err = ssh_run(target, password,
                               f'docker exec -u {REMOTE_USER} {CONTAINER} tar -C {REMOTE_DIR} -cf - '
                               f'--exclude=ctl.sock --exclude="*.py" .', timeout=60)
        if rc != 0:
            raise SystemExit('pull_failed ' + err.decode('utf-8', 'replace')[-300:])
        dest = DATA / f'resident_servo_{time.strftime("%Y%m%d_%H%M%S")}'
        dest.mkdir(parents=True)
        with tarfile.open(fileobj=BytesIO(out)) as archive:
            for member in archive.getmembers():
                if member.isfile() and '..' not in member.name and not member.name.startswith('/'):
                    archive.extract(member, dest)
        print(dest)
        return 0
    if args.command == 'watch':
        deadline = time.monotonic() + args.timeout
        while time.monotonic() < deadline:
            status = ctl(target, password, {'cmd': 'status'})
            print(json.dumps({k: status.get(k) for k in ('running', 'run', 'last_observation')},
                             ensure_ascii=False), flush=True)
            if not status.get('running'):
                print(json.dumps(status.get('last_result'), ensure_ascii=False, indent=2))
                return 0
            time.sleep(args.interval)
        print('watch timeout; node keeps running, use `stop`', file=sys.stderr)
        return 2
    if args.command == 'start':
        request = build_start_request(args)
    elif args.command == 'teach':
        request = {'cmd': 'teach', 'frames': args.frames}
    else:
        request = {'cmd': args.command}
    answer = ctl(target, password, request)
    print(json.dumps(answer, ensure_ascii=False, indent=2))
    return 0 if answer.get('ok') else 2


if __name__ == '__main__':
    raise SystemExit(main())
