#!/usr/bin/env python3
"""DAgger collection: the policy proposes, a human accepts or corrects, both get logged.

Why this exists
---------------
Behaviour cloning on 60 episodes learned three nearly identical trajectories.  On
2026-10-29 23:45 the v4 policy at position 3 executed *position 2's* routine (ID4
never moved, ID5 pushed to 407, ID6 stopped at 487) and never recovered.  Offline
metrics looked fine, because they only ever see states the demonstrations visited.

DAgger fixes exactly that: run the policy, let a human correct it where it goes
wrong, and train on ``(observation the policy saw, action the human chose)``.  The
training distribution then follows the policy's own mistakes.

Interaction
-----------
One line per step.  The policy prints its proposal, then you either accept it or
type a correction:

    <Enter>          accept the proposal as is
    5=-30 3=+10      replace the proposal (axis=delta, pulse; omit axes = 0)
    k                keep still for this step (no motion), continue
    c                close the gripper now
    p                print the proposed numbers again
    q                abort this episode (nothing is executed)

Everything is written into ``steps.jsonl`` with the same schema as the recorded
episodes, so ``load_dataset`` / ``train_bc`` can consume it directly.  Each action
row carries ``actor`` = ``policy`` (accepted) or ``human`` (corrected).

Usage
-----
    python3 scripts/dagger_collect.py --model data/bc_v4/model.pt \
        --out-root data/抓取红木块序列集合/位置3/采集_20261029 --steps 12
"""
from __future__ import annotations

import argparse
import json
import re
import sys
import time
from pathlib import Path

import torch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from load_dataset import action_vector, obs_vector           # noqa: E402
from run_policy import ARM_AXES, load_model, predict         # noqa: E402
from run_recorded_sequence import ID1_RANGE, ch_axes, move_to, pull, read_axes  # noqa: E402
from step_client import StepChannel                          # noqa: E402

CLOSE_TO = 530
ENVELOPE = {'2': (140, 880), '3': (80, 250), '4': (740, 920), '5': (380, 650), '6': (300, 700)}
SNAP = [0]


def snapshot(channel, out_dir):
    features = channel.call({'cmd': 'features'})
    axes, why = read_axes(channel)
    if axes is None:
        raise RuntimeError('bus_silent:' + str(why))
    channel.call({'cmd': 'save_frame', 'path': '/tmp/dagger_live.png'})
    image = out_dir / f'{SNAP[0]:03d}_pose{SNAP[0]}.png'
    SNAP[0] += 1
    try:
        pull('/tmp/dagger_live.png', image)
        name = image.name
    except Exception:
        name = None
    record = {'u': features.get('u'), 'v': features.get('v'),
              'y_top': features.get('y_top'), 'w': features.get('w'),
              's': features.get('s'), 'du': features.get('du'),
              'dv': features.get('dv'), 'axes': axes}
    return record, name


def parse_correction(text, axes):
    """Parse `3=154 4=834` as ABSOLUTE servo targets; return deltas.

    Every number is the value you want that joint to reach, so the operator types
    what the display already shows as 抓取位 — no `@` prefix, no mental arithmetic.
    ``3=x`` (or ``3=-``) holds an axis where it is, overriding the inherited
    policy delta.  Out-of-range targets are rejected with the valid span.
    """
    deltas = {}
    text = re.sub(r'\s*=\s*', '=', text)      # 容忍 "6 = -5"
    for token in text.replace(',', ' ').split():
        token = token.lstrip('@')             # 老的 @ 写法照旧接受
        if '=' not in token:
            raise ValueError(f'看不懂: {token}（格式：3=154）')
        axis, value = token.split('=', 1)
        axis = axis.lstrip('IDid')
        if axis != '1' and axis not in ARM_AXES:
            raise ValueError(f'只能给 1、{ARM_AXES} 里的轴，收到 {token}')
        current = int(val(axes, int(axis)))
        if value.strip() in ('x', '-', 'keep', 'K'):
            deltas[axis] = 0
            continue
        try:
            target = int(float(value))
        except ValueError:
            raise ValueError(f'看不懂的数值: {token}') from None
        low, high = (ID1_RANGE if axis == '1' else ENVELOPE[axis])
        if not low <= target <= high:
            raise ValueError(f'ID{axis}={target} 超出范围 {low}..{high}')
        deltas[axis] = target - current
    return deltas


def val(mapping, key):
    """Servo dicts come with either int or str keys depending on the source."""
    for candidate in (key, str(key)):
        if candidate in mapping:
            return mapping[candidate]
    try:
        number = int(key)
    except (TypeError, ValueError):
        return '-'
    return mapping.get(number, '-')


def load_poses(path):
    """Waypoints of the hand-tuned sequence, as int axis dicts (ID1..ID6)."""
    from replay_sequence import parse_sequence
    return parse_sequence(path)


def next_waypoint(poses, axes):
    """Nearest waypoint by the largest single-axis gap."""
    best = (None, None, None)
    for index, pose in enumerate(poses):
        gap = max(abs(int(val(axes, sid)) - int(val(pose, sid))) for sid in (2, 3, 4, 5, 6))
        if best[2] is None or gap < best[2]:
            best = (index, pose, gap)
    return best[0], best[1]


def show_pose(axes, label, tail=''):
    body = '  '.join(f'{k}={val(axes, k)}' for k in (1, 2, 3, 4, 5, 6))
    print(f'  {label}  {body}{tail}')


def show_gap_inline(axes, goal):
    """'   ‖ 差 +93 +38 -102 -35' — same order as the printed axes 3,4,5,6."""
    parts = []
    for axis in (3, 4, 5, 6):
        parts.append(f'{int(val(goal, axis)) - int(val(axes, axis)):+d}')
    return '   ‖ 差 ' + ' '.join(parts)


HOME_POSE = {2: 500, 3: 110, 4: 825, 5: 600, 6: 500}
LIFT_DY_TOP = 40      # 抬 30 pulse 后 y_top 变化小于这个值 = 木块跟着夹爪


def auto_verify_and_reset(channel, out_dir, snap_count):
    """抬升自检（木块是否跟随）→ 写 label.json → 松爪回 home。

    The lift test is the only criterion that ever matched the real outcome:
    image pose checks are defeated by the arm shadow, ID1 alone only says "closed
    on something".  Held block: y_top barely changes; block left on the table:
    y_top jumps 60-110 px.
    """
    before = channel.call({'cmd': 'features'})
    print('  [auto] 抬升自检：ID3 -30', flush=True)
    channel.call({'cmd': 'apply', 'deltas': {'3': -30}})
    time.sleep(0.6)
    after = channel.call({'cmd': 'features'})
    y0, y1 = before.get('y_top'), after.get('y_top')
    if y0 is None or y1 is None:
        verdict, detail = None, f'特征不可用 before={before.get("status")} after={after.get("status")}'
    else:
        delta = y1 - y0
        verdict = abs(delta) <= LIFT_DY_TOP
        detail = f'y_top {y0}→{y1} (Δ{delta:+d})'
    print(f'  [auto] 判定: {verdict}  {detail}', flush=True)
    label = {'kind': 'dagger_episode', 'success': verdict,
             'label_source': 'auto_lift_test', 'model': None,
             'detail': detail, 'steps': snap_count,
             'note': '全自动模式：策略驱动 + 停滞/阈值闭合 + 抬升自检'}
    (out_dir / 'label.json').write_text(json.dumps(label, ensure_ascii=False, indent=1))
    print('  [auto] 复位：松爪 + 回 home', flush=True)
    channel.call({'cmd': 'open', 'to': 300, 'tolerance': 16})
    move_to(channel, HOME_POSE, chunk=20, sink=None, tolerance=12)
    return verdict


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--model', default='data/bc_v4/model.pt')
    parser.add_argument('--out-root', required=True,
                        help='会话目录，例如 .../位置3/采集_20261029')
    parser.add_argument('--steps', type=int, default=20)
    parser.add_argument('--sequence', default=None,
                        help='本位置的动作序列 md，用于显示抓取位和下一台阶的目标值')
    parser.add_argument('--auto', action='store_true',
                        help='全自动：采纳策略、自动闭合、抬升自检、自动复位、自动打标签（人只看不用敲）')
    parser.add_argument('--auto-close', action='store_true',
                        help='连续两步没动且已在抓取位时自动闭合（策略 close 常年 0.4 到不了 0.5）')
    parser.add_argument('--steps-override-hint', action='store_true', help=argparse.SUPPRESS)
    parser.add_argument('--tag', default='dagger')
    args = parser.parse_args(argv)

    model = load_model(args.model)
    poses = load_poses(args.sequence) if args.sequence else []
    root = Path(args.out_root)
    root.mkdir(parents=True, exist_ok=True)
    out_dir = root / f'{args.tag}_{time.strftime("%Y%m%d_%H%M%S")}'
    out_dir.mkdir(parents=True, exist_ok=True)
    log_path = out_dir / 'steps.jsonl'
    (out_dir / 'meta.json').write_text(json.dumps({
        'schema': 'episode_v2', 'sequence_file': None, 'kind': 'dagger',
        'model': str(args.model), 'started': time.strftime('%Y-%m-%d %H:%M:%S'),
    }, ensure_ascii=False, indent=1))

    def write(row):
        with log_path.open('a') as handle:
            handle.write(json.dumps(row, ensure_ascii=False) + '\n')

    print(f'DAgger 采集 → {out_dir}')
    print('输入规则：所有数字都是**目标舵机值**，例如  3=154 4=834 5=550 6=495')
    print('          3=x 表示该轴不动；未写的轴沿用策略建议')
    print('          回车=采纳   k=全不动   c=闭合   p=再看   q=退出\n')

    last_action = {}
    human_steps = 0
    still_streak = 0
    with StepChannel() as channel:
        for step in range(args.steps):
            record, image = snapshot(channel, out_dir)
            proposed, close_logit = predict(model, record, step, last_action)
            snap = {'ts': time.strftime('%H:%M:%S'), 'kind': 'snapshot',
                    'tag': f'step{step}', 'axes': record['axes'],
                    'u': record['u'], 'v': record['v'], 'y_top': record['y_top'],
                    'w': record['w'], 's': record['s'],
                    'du': record['du'], 'dv': record['dv'], 'image': image}
            write(snap)
            clamped = []
            for axis in ARM_AXES:
                low, high = ENVELOPE[axis]
                current = int(val(record['axes'], int(axis)))
                want = current + int(round(proposed[axis]))
                if want < low or want > high:
                    fixed = max(low, min(high, want))
                    proposed[axis] = fixed - current
                    clamped.append(f'ID{axis}:{want}→{fixed}')
            print(f'[{step:02d}]  u={record["u"]} y_top={record["y_top"]} '
                  f'w={record["w"]}')
            if clamped:
                print('  包络裁剪（建议已改小）：' + '  '.join(clamped))
            show_pose(record['axes'], '当前    ')
            predicted = {}
            for axis in (1, 2, 3, 4, 5, 6):
                current = int(val(record['axes'], axis))
                predicted[axis] = (current + int(round(proposed[str(axis)]))
                                   if str(axis) in ARM_AXES else current)
            show_pose(predicted, '策略下一步')
            if poses:
                show_pose(poses[-1], '抓取位  ', tail=show_gap_inline(record['axes'], poses[-1]))
                index, waypoint = next_waypoint(poses, record['axes'])
                show_pose(waypoint, f'最近台阶{index}', tail=show_gap_inline(record['axes'], waypoint))
                final_gap = max(abs(int(val(poses[-1], axis)) - int(val(record['axes'], int(axis))))
                                for axis in ARM_AXES)
                if final_gap <= 12:
                    id1 = int(val(record['axes'], 1))
                    state = '夹爪还开着' if id1 < 430 else '夹爪已闭合'
                    print(f'  ★ 臂已在抓取位（最大差 {final_gap} pulse，{state}）'
                          f'→ 再微调也没用（小于死区），敲 c 闭合')
            print(f'      策略建议 Δ3={proposed["3"]:+.1f} Δ4={proposed["4"]:+.1f} '
                  f'Δ5={proposed["5"]:+.1f} Δ6={proposed["6"]:+.1f} '
                  f'close={close_logit:+.2f}')

            action = None
            if args.auto:
                action = {k: int(round(v)) for k, v in proposed.items() if abs(v) >= 1}
                actor = 'policy'
                if close_logit > 0.5:
                    action['1'] = CLOSE_TO - int(val(record['axes'], 1))
            while action is None:
                try:
                    text = input('  你的选择 > ').strip()
                except EOFError:
                    text = 'q'
                if text in ('p', 'P'):
                    print(f'      策略建议 Δ3={proposed["3"]:+.1f} Δ4={proposed["4"]:+.1f} '
                          f'Δ5={proposed["5"]:+.1f} Δ6={proposed["6"]:+.1f}')
                    continue
                if text in ('q', 'Q'):
                    print('  已放弃本集')
                    write({'ts': time.strftime('%H:%M:%S'), 'kind': 'abort',
                           'at_step': step})
                    return 1
                if text in ('k', 'K'):
                    action = {}
                    actor = 'human_hold'
                elif text in ('c', 'C'):
                    action = {'1': CLOSE_TO - int(val(record['axes'], 1))}
                    actor = 'human_close'
                elif text == '':
                    action = {k: int(round(v)) for k, v in proposed.items() if abs(v) >= 1}
                    actor = 'policy'
                    if close_logit > 0.5:
                        action['1'] = CLOSE_TO - int(val(record['axes'], 1))
                else:
                    try:
                        overrides = parse_correction(text, record['axes'])
                    except ValueError as exc:
                        print(f'  {exc}，再试一次')
                        continue
                    # 你的纠正只覆盖你点名的轴，其余沿用策略建议（更接近人的直觉：
                    # 「我只改 ID6」不等于「把 ID3/ID5 也停掉」）。想让某轴别动就写 3=0。
                    action = {k: int(round(v)) for k, v in proposed.items() if abs(v) >= 1}
                    inherited = dict(action)
                    action.update(overrides)
                    action = {k: v for k, v in action.items() if int(v) != 0}
                    actor = 'human'
                    rest = {k: v for k, v in inherited.items() if k not in overrides}
                    if rest:
                        print('  其余沿用策略：' + '  '.join(f'{k}={v:+d}' for k, v in rest.items()))
            if actor.startswith('human'):
                human_steps += 1

            if not action:
                write({'ts': time.strftime('%H:%M:%S'), 'kind': 'action', 'actor': actor,
                       'action': {}, 'realised': {}, 'before': ch_axes(record['axes']),
                       'after': ch_axes(record['axes']), 'status': 'NO_MOVE'})
                last_action = {k: 0 for k in ARM_AXES}
                print('  （不动）\n')
                continue

            before = ch_axes(record['axes'])
            arm_action = {k: v for k, v in action.items() if k != '1'}
            if arm_action:
                status = move_to(channel,
                                 {int(k): int(before[k]) + int(v) for k, v in arm_action.items()},
                                 chunk=20, sink=None)
                after_arm, why = read_axes(channel, quiet=True)
                if after_arm is None:
                    print(f'  !! 读不到位形（{why}），本集中止\n')
                    write({'ts': time.strftime('%H:%M:%S'), 'kind': 'bus_silent',
                           'at_step': step, 'reason': why})
                    break
                realised = {k: int(after_arm[k]) - int(before[k]) for k in arm_action}
                written = {k: int(v) for k, v in arm_action.items()}
                write({'ts': time.strftime('%H:%M:%S'), 'kind': 'action', 'actor': actor,
                       'action': written, 'realised': realised,
                       'before': before, 'after': after_arm, 'status': status})
                print(f'  [腕部] {written} → 实际 {realised} ({status})')
                before = ch_axes(after_arm)
            if '1' in action and int(action['1']) != 0:
                want_id1 = int(before['1']) + int(action['1'])
                print(f'  [ID1] 目标 {want_id1}')
                reply = channel.call({'cmd': 'open', 'to': want_id1, 'tolerance': 16})
                after = reply.get('after')
                if not after:
                    after, why = read_axes(channel, quiet=True)
                status = reply.get('status') if after else 'BUS_SILENT'
                realised = {'1': (int(after['1']) - int(before['1'])) if after else 0}
                write({'ts': time.strftime('%H:%M:%S'), 'kind': 'action', 'actor': actor,
                       'action': {'1': int(action['1'])}, 'realised': realised,
                       'before': before, 'after': after, 'status': status})
                closing = want_id1 > int(before['1'])
                print(f'  [{"闭合" if closing else "张开"}] {status} '
                      f'ID1={None if not after else after["1"]}')
                last_action = {'1': float(action['1'])}
                if closing:
                    # 闭合之后补一张快照：load_dataset 只在「相邻快照之间」聚合动作，
                    # 闭合动作如果落在最后一张快照之后就会整条丢失，模型也就学不到该何时闭合。
                    s_record, s_image = snapshot(channel, out_dir)
                    write({'ts': time.strftime('%H:%M:%S'), 'kind': 'snapshot',
                           'tag': 'after_close', 'axes': s_record['axes'],
                           'u': s_record['u'], 'v': s_record['v'], 'y_top': s_record['y_top'],
                           'w': s_record['w'], 's': s_record['s'],
                           'du': s_record['du'], 'dv': s_record['dv'], 'image': s_image})
                    if args.auto:
                        auto_verify_and_reset(channel, out_dir, snap_count=SNAP[0])
                    print()
                    break
                print()
            moved = max((abs(int(realised.get(k, 0))) for k in written), default=0)
            still_streak = still_streak + 1 if moved <= 2 else 0
            near = poses and max(abs(int(val(poses[-1], a)) - int(val(after_arm, a)))
                                 for a in ARM_AXES) <= 15
            if still_streak >= 2 and near:
                print(f'  ⚠ 连续 {still_streak} 步基本没动，且已在抓取位附近'
                      f'（策略 close={close_logit:+.2f} 到不了阈值）')
                if args.auto_close or args.auto:
                    want = CLOSE_TO
                    print(f'  → 自动闭合（--auto-close），ID1 目标 {want}')
                    reply = channel.call({'cmd': 'open', 'to': want, 'tolerance': 16})
                    after = reply.get('after') or (read_axes(channel, quiet=True)[0])
                    write({'ts': time.strftime('%H:%M:%S'), 'kind': 'action',
                           'actor': 'auto_close',
                           'action': {'1': want - int(after_arm['1'])},
                           'realised': {'1': (int(after['1']) - int(after_arm['1'])) if after else 0},
                           'before': after_arm, 'after': after, 'status': reply.get('status')})
                    print(f'  [auto_close] ID1={None if not after else after["1"]}')
                    s_record, s_image = snapshot(channel, out_dir)
                    write({'ts': time.strftime('%H:%M:%S'), 'kind': 'snapshot',
                           'tag': 'after_close', 'axes': s_record['axes'],
                           'u': s_record['u'], 'v': s_record['v'], 'y_top': s_record['y_top'],
                           'w': s_record['w'], 's': s_record['s'],
                           'du': s_record['du'], 'dv': s_record['dv'], 'image': s_image})
                    if args.auto:
                        auto_verify_and_reset(channel, out_dir, snap_count=SNAP[0])
                    break
                print('  → 建议直接敲 c 闭合（或加 --auto-close 让我自动做）')
            last_action = {k: float(v) for k, v in written.items()}
            print()

    (out_dir / 'dagger.json').write_text(json.dumps({
        'model': str(args.model), 'human_steps': human_steps,
        'steps': SNAP[0], 'finished': time.strftime('%Y-%m-%d %H:%M:%S'),
    }, ensure_ascii=False, indent=1))
    print(f'本集完成：{SNAP[0]} 步，人工介入 {human_steps} 步')
    print(f'目录：{out_dir}')
    print('记得做抬升验证，然后把 label.json 写成 success=true/false')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
