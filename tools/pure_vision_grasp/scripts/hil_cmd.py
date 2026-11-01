#!/usr/bin/env python3
"""One supervised step at a time, for human-in-the-loop data collection.

Why a CLI of one step
---------------------
The 2026-10-28 table collision came from a loop that kept issuing moves toward
the table with no per-step check: six consecutive ID4 steps, `NOT_REACHED`
never treated as a stop, and no notion of where the table is.  A person watching
is the only safety layer this rig has right now, so the loop is cut down to one
action per human decision.  Every action returns a fresh measurement and a fresh
frame, and a stall stops the episode on its own.

Commands
--------
    python3 scripts/hil_cmd.py show                  # state + features + frame
    python3 scripts/hil_cmd.py move 4:+8 6:-6        # one supervised action
    python3 scripts/hil_cmd.py open 300              # absolute ID1 target
    python3 scripts/hil_cmd.py close 530             # close probe with stall trail
    python3 scripts/hil_cmd.py park                  # back to the home pose
    python3 scripts/hil_cmd.py log                   # dump this episode's rows

Guards (deliberately conservative, no calibration needed)
--------------------------------------------------------
  * hard pose envelope, checked before anything is sent
  * near-field limit: with the block wider than ``NEAR_W`` px the camera is close,
    so ID4 steps are capped at ``NEAR_ID4_STEP`` and must be asked for explicitly
  * stall detection: a move that realises < ``STALL_FRACTION`` of the request is
    reported as STALL and ends the episode session (sticky lock file)
  * close probe reports the whole advance trail, so a stall against the table is
    distinguishable from a stall against the block by comparing with the free
    close reference
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from step_client import StepChannel  # noqa: E402

DATA = HERE.parent / 'data/hil_supervised_20261028'
LOCK = Path('/tmp/hil_step_locked')
IMAGE = Path('/tmp/hil_live.png')
HOME = {'1': 300, '2': 500, '3': 113, '4': 830, '5': 595, '6': 500}

# 与 run_recorded_sequence.ENVELOPE 保持一致：/ws/docs/舵机值变化参考.md 的机械极限，向内留 5 pulse
ENVELOPE = {
    '1': (165, 655),
    '2': (145, 875),
    '3': (145, 855),
    '4': (135, 1000),  # 2026-11-01 用户确认极限 1000；与 run_recorded_sequence 保持一致
    '5': (135, 875),
    '6': (125, 875),
}
NEAR_W = 170          # block wider than this => camera is in the near field
NEAR_ID4_STEP = 6     # never take a bigger ID4 bite in the near field
MAX_STEP = 30
STALL_FRACTION = 0.4  # realised/target below this counts as a stall


def now():
    return time.strftime('%H:%M:%S')


def emit(**row):
    print(json.dumps(row, ensure_ascii=False))


def append(row):
    DATA.mkdir(parents=True, exist_ok=True)
    path = DATA / f'episode_{time.strftime("%Y%m%d")}.jsonl'
    with path.open('a') as handle:
        handle.write(json.dumps(row, ensure_ascii=False) + '\n')
    return path


def pull_image(remote='/tmp/hil_live.png', local=None):
    """Copy the frame from the container to this machine (2 hops)."""
    local = local or str(IMAGE)
    try:
        sys.path.insert(0, '/ws/docs/真机/tmp/commands')
        import command_config as cfg
        password = cfg.ARM_SSH_PASSWORD
        target = cfg.ROBOT_SSH_TARGET
        subprocess.run(['sshpass', '-p', password, 'ssh', '-o', 'StrictHostKeyChecking=no',
                        target, f'docker cp ArmPiUltra:{remote} {remote}'],
                       capture_output=True, timeout=45)
        subprocess.run(['sshpass', '-p', password, 'scp', '-o', 'StrictHostKeyChecking=no',
                        f'{target}:{remote}', local],
                       capture_output=True, timeout=60)
    except Exception as exc:
        return str(exc)
    return local


def snapshot(channel, tag):
    features = channel.call({'cmd': 'features'})
    axes = channel.call({'cmd': 'state'})['axes']
    channel.call({'cmd': 'save_frame', 'path': '/tmp/hil_live.png'})
    local = pull_image()
    row = {'ts': now(), 'tag': tag, 'axes': axes,
           'u': features.get('u'), 'v': features.get('v'), 'y_top': features.get('y_top'),
           'w': features.get('w'), 's': features.get('s'),
           'du': features.get('du'), 'dv': features.get('dv'),
           'status': features.get('status')}
    append(row)
    emit(**row)
    print(f'frame -> {local}   (block u={row["u"]} y_top={row["y_top"]} w={row["w"]}'
          f'  pose 3={axes["3"]} 4={axes["4"]} 5={axes["5"]} 6={axes["6"]} 1={axes["1"]})')
    return row


def check_envelope(targets):
    for sid, want in targets.items():
        low, high = ENVELOPE[sid]
        if not low <= want <= high:
            return f'axis_{sid}_target_{want}_outside_{low}_{high}'
    return None


def parse_token(token):
    """'5:+20' -> ('move', {'5': 20}); 'close' -> ('close', None)."""
    token = token.strip()
    if not token:
        return None
    if token in ('close', 'park', 'show'):
        return token, None
    if token.startswith('open:'):
        return 'open', int(token.split(':', 1)[1])
    if token.startswith('lift:'):
        return 'lift', int(token.split(':', 1)[1])
    if ':' in token:
        sid, value = token.split(':', 1)
        return 'move', {sid.strip(): int(value)}
    raise SystemExit(f'unparsable_token:{token}')


def cmd_play(channel, args):
    """Run a whole demonstrated sequence, recording (state, action) per step.

    One message from the operator == one episode == one demonstration.
    Every step stores the observation taken *before* the action, so the same
    episode serves behaviour cloning and offline RL (with the close probe's
    contact flag as the terminal reward).
    """
    tokens = [tok for tok in (parse_token(part) for part in args.sequence)
              if tok]
    episode = {'episode': time.strftime('%Y%m%d_%H%M%S'),
               'block_hint': args.block_hint, 'steps': []}
    for index, (kind, payload) in enumerate(tokens):
        if LOCK.exists():
            emit(status='LOCKED', at_step=index, reason=LOCK.read_text().strip()[:160])
            break
        before = snapshot(channel, f'step{index}_before')
        started = time.monotonic()
        if kind == 'move':
            deltas = {sid: value for sid, value in payload.items()}
            axes = before['axes']
            bad = [sid for sid in deltas if sid not in ('2', '3', '4', '5', '6')]
            if bad:
                emit(status='REFUSED', at_step=index, reason=f'axes_{bad}')
                break
            if any(abs(v) > MAX_STEP for v in deltas.values()):
                emit(status='REFUSED', at_step=index, reason=f'step_above_{MAX_STEP}')
                break
            near = (before['w'] or 0) > NEAR_W
            if near and abs(deltas.get('4', 0)) > NEAR_ID4_STEP:
                emit(status='REFUSED', at_step=index, reason='near_field_id4_step',
                     limit=NEAR_ID4_STEP)
                break
            targets = {sid: axes[sid] + value for sid, value in deltas.items()}
            problem = check_envelope(targets)
            if problem:
                emit(status='REFUSED', at_step=index, reason=problem)
                break
            reply = channel.call({'cmd': 'apply', 'deltas': deltas})
            realised = {sid: reply['after'][sid] - axes[sid] for sid in deltas}
            stalled = [sid for sid, value in deltas.items()
                       if abs(value) >= 4 and abs(realised[sid]) < abs(value) * STALL_FRACTION]
            episode['steps'].append({'i': index, 'state': before, 'action': deltas,
                                     'realised': realised, 'next': reply['after'],
                                     'status': reply['status']})
            emit(step=index, action=deltas, realised=realised, status=reply['status'],
                 axes=reply['after'], w=before['w'])
            if stalled:
                LOCK.write_text(f'stall at step {index}: requested {deltas}, '
                                f'realised {realised}')
                emit(status='STALL', at_step=index, axes=stalled, locked=True)
                break
        elif kind == 'open':
            reply = channel.call({'cmd': 'open', 'to': payload})
            episode['steps'].append({'i': index, 'state': before, 'action': {'open': payload},
                                     'status': reply['status'], 'next': reply['after']})
            emit(step=index, action={'open': payload}, status=reply['status'],
                 id1=reply['after']['1'])
        elif kind == 'lift':
            reply = channel.call({'cmd': 'apply', 'deltas': {'3': payload}})
            episode['steps'].append({'i': index, 'state': before, 'action': {'3': payload},
                                     'status': reply['status'], 'next': reply['after']})
            emit(step=index, action={'3': payload}, status=reply['status'], axes=reply['after'])
        elif kind == 'close':
            reply = channel.call({'cmd': 'grab', 'open_to': args.open_to,
                                  'close_to': args.close_to, 'step': args.close_step,
                                  'contact_advance': args.contact_advance}, timeout_s=240)
            episode['steps'].append({'i': index, 'state': before, 'action': {'close': args.close_to},
                                     'status': reply['status'], 'contact': reply.get('contact'),
                                     'stall_id1': reply.get('stall_id1'),
                                     'trail': reply.get('trail'), 'next': None})
            emit(step=index, action='close', status=reply['status'],
                 contact=reply.get('contact'), stall_id1=reply.get('stall_id1'),
                 sec=round(time.monotonic() - started, 1))
            if reply.get('contact'):
                episode['contact'] = True
            break
        elif kind == 'park':
            cmd_park(channel, args)
            break
        elif kind == 'show':
            snapshot(channel, f'step{index}_show')
    final = snapshot(channel, 'episode_final')
    episode['final'] = final
    path = DATA / 'episodes.jsonl'
    DATA.mkdir(parents=True, exist_ok=True)
    with path.open('a') as handle:
        handle.write(json.dumps(episode, ensure_ascii=False) + '\n')
    emit(status='EPISODE_RECORDED', episode=episode['episode'],
         steps=len(episode['steps']), contact=episode.get('contact', False),
         file=str(path))
    return 0


def cmd_show(channel, args):
    snapshot(channel, 'show')


def cmd_move(channel, args):
    if LOCK.exists():
        emit(status='LOCKED', reason=LOCK.read_text().strip()[:200],
             hint='inspect, then: rm /tmp/hil_step_locked')
        return 2
    deltas = {}
    for pair in args.deltas:
        sid, value = pair.split(':')
        deltas[sid.strip()] = int(value)
    axes = channel.call({'cmd': 'state'})['axes']
    features = channel.call({'cmd': 'features'})
    width = features.get('w') or 0
    near = width > NEAR_W
    for sid, value in deltas.items():
        if sid not in ('2', '3', '4', '5', '6'):
            emit(status='REFUSED', reason=f'axis_{sid}_not_allowed')
            return 2
        if abs(value) > MAX_STEP:
            emit(status='REFUSED', reason=f'axis_{sid}_step_{value}_above_{MAX_STEP}')
            return 2
        if sid == '4' and near and abs(value) > NEAR_ID4_STEP and not args.force_near:
            emit(status='REFUSED', reason='near_field_id4_step_too_big',
                 w=width, limit=NEAR_ID4_STEP, hint='use smaller steps, or --force-near')
            return 2
    targets = {sid: axes[sid] + value for sid, value in deltas.items()}
    problem = check_envelope(targets)
    if problem:
        emit(status='REFUSED', reason=problem, targets=targets)
        return 2
    started = time.monotonic()
    reply = channel.call({'cmd': 'apply', 'deltas': deltas})
    elapsed = round(time.monotonic() - started, 2)
    realised = {}
    stalled = []
    for sid, value in deltas.items():
        moved = reply['after'][sid] - axes[sid]
        realised[sid] = moved
        if abs(value) >= 4 and abs(moved) < abs(value) * STALL_FRACTION:
            stalled.append(sid)
    row = {'ts': now(), 'tag': 'move', 'requested': deltas, 'realised': realised,
           'before': axes, 'after': reply['after'], 'status': reply['status'],
           'near': near, 'w': width, 'sec': elapsed}
    append(row)
    emit(**row)
    if stalled:
        LOCK.write_text(f'{now()} stall on axes {stalled}: requested {deltas}, '
                        f'realised {realised}. Episode ended; inspect the rig.')
        emit(status='STALL', axes=stalled, locked=True,
             hint='servo did not follow the command: contact, mechanical stop, or table')
        return 3
    snapshot(channel, 'after_move')


def cmd_open(channel, args):
    reply = channel.call({'cmd': 'open', 'to': args.value})
    append({'ts': now(), 'tag': 'open', 'reply': reply})
    emit(status=reply['status'], id1=reply['after']['1'], reason=reply.get('reason'))


def cmd_close(channel, args):
    reply = channel.call({'cmd': 'grab', 'open_to': args.open_to, 'close_to': args.value,
                          'step': args.step, 'contact_advance': args.contact_advance},
                         timeout_s=240)
    append({'ts': now(), 'tag': 'close', 'reply': reply})
    emit(status=reply['status'], contact=reply.get('contact'),
         stall_id1=reply.get('stall_id1'))
    for row in reply.get('trail', []):
        emit(trail=row)


def cmd_lift(channel, args):
    reply = channel.call({'cmd': 'apply', 'deltas': {'3': args.pulses}})
    append({'ts': now(), 'tag': 'lift', 'reply': reply})
    emit(status=reply['status'], after=reply['after'])


def cmd_park(channel, args):
    if LOCK.exists():
        emit(status='LOCKED', reason=LOCK.read_text().strip()[:200])
        return 2
    for _ in range(10):
        axes = channel.call({'cmd': 'state'})['axes']
        deltas = {sid: max(-30, min(30, HOME[sid] - axes[sid]))
                  for sid in ('1', '2', '3', '4', '5', '6') if abs(HOME[sid] - axes[sid]) > 3}
        if not deltas:
            break
        reply = channel.call({'cmd': 'apply', 'deltas': deltas})
        emit(step=deltas, status=reply['status'], after=reply['after'])
    snapshot(channel, 'park')


def cmd_unlock(channel, args):
    if LOCK.exists():
        LOCK.unlink()
    emit(status='UNLOCKED')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest='command', required=True)
    sub.add_parser('show')
    move = sub.add_parser('move')
    move.add_argument('deltas', nargs='+')
    move.add_argument('--force-near', action='store_true')
    open_cmd = sub.add_parser('open')
    open_cmd.add_argument('value', type=int)
    close = sub.add_parser('close')
    close.add_argument('value', type=int)
    close.add_argument('--open-to', type=int, default=280)
    close.add_argument('--step', type=int, default=45)
    close.add_argument('--contact-advance', type=int, default=10)
    lift = sub.add_parser('lift')
    lift.add_argument('pulses', type=int)
    sub.add_parser('park')
    sub.add_parser('unlock')
    play = sub.add_parser('play')
    play.add_argument('sequence', nargs='+')
    play.add_argument('--block-hint', default='')
    play.add_argument('--open-to', type=int, default=280)
    play.add_argument('--close-to', type=int, default=520)
    play.add_argument('--close-step', type=int, default=45)
    play.add_argument('--contact-advance', type=int, default=10)
    args = parser.parse_args(argv)

    handlers = {'show': cmd_show, 'move': cmd_move, 'open': cmd_open, 'close': cmd_close,
                'lift': cmd_lift, 'park': cmd_park, 'unlock': cmd_unlock, 'play': cmd_play}
    with StepChannel() as channel:
        return handlers[args.command](channel, args) or 0


if __name__ == '__main__':
    raise SystemExit(main())
