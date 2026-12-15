#!/usr/bin/env python3
"""Execute a recorded absolute-pose sequence and record one frame per step.

The operator hand-tuned the sequence ``动作序列_微调到能抓.md`` (a list of
``ros2 topic pub`` blocks).  This script replays it in order, moving to each
absolute pose in bounded chunks, and after every chunk writes:

  * ``steps.jsonl`` — full pose, block features (u, v, y_top, w, s), status
  * ``NNN_<tag>.png`` — the wrist frame at that moment

Output goes under ``data/抓取红木块序列集合/<位置>/复现_<时间戳>/``.

ID1 (gripper) is only ever commanded as an absolute target inside
[250, 545]; everything else goes through the resident step server's guards.
"""
from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from step_client import StepChannel  # noqa: E402

PAIR = re.compile(r'id:\s*(\d+),\s*position:\s*(\d+)')
WS = HERE.parents[1]
# 包络来自 /ws/docs/舵机值变化参考.md（用户手写标定表，勿改），向内留 5 pulse 余量。
#   表里是各舵机相对母杆的机械极限：160/660 夹爪、140/880 腕部、90/860 腕（2026-11-12
#   用户实测 ID3 可到 90，「更往下」）、130/1000 肘、130/880 肩后、120/880 底部旋转。
# 用户明确要求用最大范围：任何一边都按表的限位，实际需要时由人现场判断。
ID1_RANGE = (165, 655)
ENVELOPE = {'2': (145, 875),   # 500=水平，380 pulse = 90°
            '3': (95, 855),   # 2026-11-12 用户更新标定表：ID3 可到 90（「更往下」），此前卡在
                              # 145 让闭爪前校正的 ID3 118 永远到不了，夹爪停在物体后方 2-3 cm
            '4': (135, 1000),  # 2026-11-01 用户确认 ID4 机械极限就是 1000（标定表：1000 靠近前极限），不留余量。注意 2026-10-28 曾在 ID4=907 撞过桌面：逐轴包络不防撞，防撞靠各脚本的深度下限
            '5': (135, 875),
            '6': (125, 875)}


def parse_poses(path):
    poses = []
    for block in Path(path).read_text(encoding='utf-8').split('```bash')[1:]:
        pairs = PAIR.findall(block.split('```')[0])
        if len(pairs) == 6:
            poses.append({int(sid): int(pos) for sid, pos in pairs})
    return poses


def pull(remote, local):
    sys.path.insert(0, '/ws/docs/真机/tmp/commands')
    import command_config as cfg
    subprocess.run(['sshpass', '-p', cfg.ARM_SSH_PASSWORD, 'ssh',
                    '-o', 'StrictHostKeyChecking=no', cfg.ROBOT_SSH_TARGET,
                    f'docker cp ArmPiUltra:{remote} {remote}'],
                   capture_output=True, timeout=45)
    subprocess.run(['sshpass', '-p', cfg.ARM_SSH_PASSWORD, 'scp',
                    '-o', 'StrictHostKeyChecking=no', f'{cfg.ROBOT_SSH_TARGET}:{remote}', str(local)],
                   capture_output=True, timeout=90)


_snapshots = [0]


def record(channel, out_dir, rows, tag):
    features = channel.call({'cmd': 'features'})
    axes = channel.call({'cmd': 'state'})['axes']
    channel.call({'cmd': 'save_frame', 'path': '/tmp/hil_live.png'})
    image = out_dir / f'{_snapshots[0]:03d}_{tag}.png'
    _snapshots[0] += 1
    try:
        pull('/tmp/hil_live.png', image)
    except Exception:
        image = None
    row = {'ts': time.strftime('%H:%M:%S'), 'kind': 'snapshot', 'tag': tag, 'axes': axes,
           'u': features.get('u'), 'v': features.get('v'), 'y_top': features.get('y_top'),
           'w': features.get('w'), 's': features.get('s'),
           'du': features.get('du'), 'dv': features.get('dv'),
           'status': features.get('status'),
           'image': None if image is None else image.name}
    rows.append(row)
    with (out_dir / 'steps.jsonl').open('a') as handle:
        handle.write(json.dumps(row, ensure_ascii=False) + '\n')
    print(json.dumps({k: row[k] for k in ('tag', 'axes', 'u', 'v', 'y_top', 'w')},
                     ensure_ascii=False), flush=True)
    return row


SILENT_DELAYS = (0.5, 1.5, 3.0, 3.0)  # 重试之间等多久（共约 8 s；2026-12-15 加第 4 次）


def read_axes(channel, attempts=4, delays=SILENT_DELAYS, quiet=False):
    """Read all six positions, retrying through the intermittent silent bus.

    The hardware service intermittently answers ``success=True`` with empty or
    partial positions (``missing_axis``) and recovers on its own; a manual retry
    is what has always cleared it.  Three attempts with growing waits cover ~5 s,
    which in practice outlasts every episode of silence seen so far.

    The 2026-10-29 06:08 episode died with ``TypeError: 'NoneType' object is not
    subscriptable`` because the caller indexed the reply directly; returning an
    explicit ``(None, reason)`` keeps the fault a readable abort instead of a
    crash.
    """
    last = None
    for index in range(max(1, attempts)):
        reply = channel.call({'cmd': 'state'})
        axes = reply.get('axes')
        if axes:
            return {str(k): int(v) for k, v in axes.items()}, None
        last = reply
        reason = (reply or {}).get('reason') or 'no_axes'
        if index + 1 < attempts:
            wait = delays[min(index, len(delays) - 1)]
            if not quiet:
                print(f'   总线静默（{reason}），{wait:.1f}s 后重试 {index + 1}/{attempts}',
                      flush=True)
            time.sleep(wait)
    return None, (last or {}).get('reason') or 'no_axes'


def ch_axes(axes):
    """Snapshot an axis dict so later mutation cannot rewrite history."""
    return {str(k): int(v) for k, v in axes.items()}


def tol_for(sid, tolerance, id1_tolerance):
    """Per-axis arrival tolerance.

    The bus servos ignore commands below ~5 pulses, so a 3-pulse tolerance can
    never be met: the loop retries the same 5-pulse request until it runs out of
    iterations, which is exactly how the 2026-10-28 23:51 episode ended with 35
    NOT_REACHED rows and no gripper close.  Arm axes get a deadband-sized
    tolerance; ID1 gets a wider one because its readback carries a ~13 pulse bias.
    """
    sid = str(sid)
    if sid == '1':
        return id1_tolerance
    # Loaded axes ignore small commands, so demanding a few pulses of accuracy is
    # asking the impossible and the loop just re-requests forever.
    # Measured 2026-10-29: ID4 discarded -8/-9/-12 (moved 0/0/1) and ID5 discarded
    # -20 (moved 0), while +-40 moved 30-37 pulses on both.
    # 容差不能大于死区，否则「请求 24、容差 25」会被判成已经在位、一步不动
    # （2026-10-30 04:57 的 5/6/7 三步就是这样白走的）。死区交给 move_to 的
    # 放大重试处理：一次没动就 ×2 再试。
    LOADED_TOLERANCE = {'4': 12, '5': 15}
    if sid in LOADED_TOLERANCE:
        return max(tolerance, LOADED_TOLERANCE[sid])
    return tolerance


def move_to(channel, pose, tolerance=8, chunk=20, sink=None,
            id1_tolerance=16, deadband=2, max_rounds=20):
    """Drive to an absolute pose, reporting every applied chunk through ``sink``.

    Two behaviours matter for data collection:

    * an axis whose command realises less than ``deadband`` pulses is marked stuck
      and dropped from later rounds, instead of being retried forever;
    * ID1 is only commanded once every other axis is either arrived or stuck, so
      the gripper still closes even when an arm axis sits a few pulses off.
    """
    pose = {str(k): v for k, v in pose.items()}      # 调用方有时用 int 键，统一成字符串
    last = 'ALREADY_THERE'
    stuck = set()
    # 死区不是「卡死」：舵机带负载时会忽略小指令（实测 ID5 请求 -20 走 0，
    # ID4 请求 -8/-9/-12 走 0/0/1）。第一次没动就加大步长再来一次，
    # 连续两次不动才判 stuck，否则小步永远推不动、策略会不断加码直到冲过头。
    stalls = {}
    overshot = set()     # 越过目标后不再放大步长，否则会来回震荡（2026-10-30 实测 ID3 振荡 20 轮）
    for _ in range(max_rounds):
        axes, why = read_axes(channel)
        if axes is None:
            print(f'  bus_silent: {why}', flush=True)
            return 'BUS_SILENT'
        need = {}
        skipped = []
        for sid in pose:
            diff = int(pose[str(sid)]) - int(axes[str(sid)])
            if str(sid) in stuck:
                continue
            tol = tol_for(sid, tolerance, id1_tolerance)
            if abs(diff) > tol:
                need[sid] = diff
            elif diff:
                skipped.append(f'ID{sid} 差 {diff:+d} < 容差 {tol}')
        if not need:
            if skipped:
                # 别静默跳过：告诉调用者「这些差值小于死区，物理上动不了」
                print('  跳过（小于死区）：' + '，'.join(skipped), flush=True)
            return last

        if all(str(sid) == '1' for sid in need):
            want = max(ID1_RANGE[0], min(ID1_RANGE[1], int(pose['1'])))
            before_open = ch_axes(axes)
            reply = channel.call({'cmd': 'open', 'to': want, 'tolerance': id1_tolerance})
            last = reply['status']
            if sink:
                after = reply.get('after')
                if not after:
                    after, why = read_axes(channel, quiet=True)
                if not after:
                    # 读不回来就只能停在闭合这一步：不知道爪停在哪，不能继续往下走
                    print(f'  bus_silent after open: {why}', flush=True)
                    return 'BUS_SILENT'
                sink({'1': want},
                     {'1': int(after['1']) - int(before_open['1'])},
                     reply, before_open)
            return last

        chunked = {}
        for sid, diff in need.items():
            if str(sid) == '1':
                continue
            low, high = ENVELOPE[str(sid)]
            scale = 1 if str(sid) in overshot else 1 + stalls.get(str(sid), 0)
            step = int(round(max(-chunk, min(chunk, diff)) * scale))
            if scale == 1 and abs(step) > abs(diff):
                step = diff                            # 首次不越过目标
            # 重试时允许越过目标：舵机死区约 25-30 pulse，若剩余差只有 24，
            # 「请求 24 且不越过目标」永远小于死区 → 一动不动。
            # 宁可多走一点，下一轮再收（收不回来就按容差接受）。
            low_gap, high_gap = ENVELOPE[str(sid)]
            target = int(axes[str(sid)]) + step
            step = int(max(low_gap, min(high_gap, target)) - int(axes[str(sid)]))
            if not low <= int(axes[str(sid)]) + step <= high:
                print(f'  REFUSED axis {sid}: {axes[str(sid)]}{step:+d} outside {low}..{high}',
                      flush=True)
                stuck.add(str(sid))
                continue
            chunked[str(sid)] = step
        if not chunked:
            continue

        before_apply = ch_axes(axes)
        reply = channel.call({'cmd': 'apply', 'deltas': chunked})
        last = reply['status']
        after = reply.get('after')
        if not after:
            after, why = read_axes(channel, quiet=True)
        if not after:
            # 动作已经发出去了，但读不回来：既不能算 realised，也不能假装成功
            print(f'  bus_silent after apply: {why}', flush=True)
            return 'BUS_SILENT'
        after = {str(k): v for k, v in after.items()}      # 键类型不统一，统一成字符串
        realised = {s: after[str(s)] - int(axes[str(s)]) for s in chunked}
        if sink:
            sink(dict(chunked), realised, reply, before_apply)
        for sid, value in chunked.items():
            remaining = int(pose[str(sid)]) - int(after[str(sid)])
            if remaining and (remaining > 0) != (value > 0):
                overshot.add(str(sid))
            if abs(realised[sid]) < deadband and abs(value) >= deadband:
                stalls[str(sid)] = stalls.get(str(sid), 0) + 1
                if stalls[str(sid)] >= 2:
                    stuck.add(str(sid))
                    print(f'  axis {sid} stuck (requested {value}, moved {realised[sid]})',
                          flush=True)
                else:
                    print(f'  axis {sid} 没动 (requested {value})，加大步长重试', flush=True)
    return last


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--sequence',
                        default=str(HERE.parent / 'data/抓取红木块序列集合/位置1/动作序列_微调到能抓.md'))
    parser.add_argument('--out-root', default=str(HERE.parent / 'data/抓取红木块序列集合/位置1'))
    parser.add_argument('--chunk', type=int, default=20)
    parser.add_argument('--tolerance', type=int, default=8,
                        help='腕部轴到位容差（pulse）；死区约 5，设 3 会永远达不到')
    parser.add_argument('--id1-tolerance', type=int, default=16,
                        help='ID1 到位容差；回读有 ~13 pulse 系统偏置')
    parser.add_argument('--deadband', type=int, default=2,
                        help='实测位移小于该值即判定该轴卡住，不再重试')
    parser.add_argument('--home-tol', type=int, default=8,
                        help='ID2..ID6 tolerance for "already home", pulses')
    parser.add_argument('--home-tol-id1', type=int, default=25,
                        help='ID1 tolerance for "already home" (readback bias ~13)')
    args = parser.parse_args(argv)

    poses = parse_poses(args.sequence)
    stamp = time.strftime('%Y%m%d_%H%M%S')
    out_dir = Path(args.out_root) / f'复现_{stamp}'
    out_dir.mkdir(parents=True, exist_ok=True)
    print(f'{len(poses)} poses -> {out_dir}')
    rows = []

    def write_row(row):
        with (out_dir / 'steps.jsonl').open('a') as handle:
            handle.write(json.dumps(row, ensure_ascii=False) + '\n')

    def sink(action, realised, reply, before):
        row = {'ts': time.strftime('%H:%M:%S'), 'kind': 'action',
               'action': action, 'realised': realised,
               'before': before, 'after': reply.get('after'),
               'status': reply.get('status')}
        rows.append(row)
        write_row(row)
        print('  [action] ' + json.dumps({k: row[k] for k in
                                          ('action', 'realised', 'status')},
                                         ensure_ascii=False), flush=True)

    (out_dir / 'meta.json').write_text(json.dumps({
        'schema': 'episode_v2', 'sequence_file': str(args.sequence),
        'poses': len(poses), 'chunk': args.chunk, 'tolerance': args.tolerance,
        'id1_tolerance': args.id1_tolerance, 'deadband': args.deadband,
        'home_tol': [args.home_tol, args.home_tol_id1],
        'started': stamp}, ensure_ascii=False, indent=1))

    with StepChannel() as channel:
        probe, why = read_axes(channel, attempts=3, delays=(0.5, 1.5, 3.0))
        if probe is None:
            print(f'ABORT bus_silent: 舵机读不到位置（{why}）', flush=True)
            print('  3 次重试（约 5 s）都失败 → 不是瞬时静默，服务端已卡死。', flush=True)
            print('  跑 bash /ws/tools/arm_visual_servo_external/src/command/12_hw_recover.sh', flush=True)
            print('  若重拉后 30 min 内又卡 → 需物理断电重开舵机电源（电池开关）。', flush=True)
            (out_dir / 'aborted.json').write_text(json.dumps(
                {'schema': 'episode_v2', 'aborted': 'bus_silent', 'reason': why,
                 'at': time.strftime('%Y-%m-%d %H:%M:%S')}, ensure_ascii=False, indent=1))
            return 2
        record(channel, out_dir, rows, 'initial')
        for index, pose in enumerate(poses):
            # 已经在 home 就跳过第 0 段（序列首行就是 home）
            if index == 0:
                axes, why = read_axes(channel)
                if axes is None:
                    print(f'pose 0 check skipped: bus_silent ({why})', flush=True)
                    write_row({'ts': time.strftime('%H:%M:%S'), 'kind': 'bus_silent',
                               'stage': 'pose0_check', 'reason': why})
                    break
                worst = max(abs(int(axes[str(sid)]) - int(pose[str(sid)])) for sid in pose)
                id1_gap = abs(int(axes['1']) - int(pose['1']))
                rest = max(abs(int(axes[str(sid)]) - int(pose[str(sid)]))
                           for sid in pose if sid != 1)
                if rest <= args.home_tol and id1_gap <= args.home_tol_id1:
                    print(f'pose 0 skipped: already home (worst={worst}, id1={id1_gap})',
                          flush=True)
                    write_row({'ts': time.strftime('%H:%M:%S'), 'kind': 'skip_home',
                               'axes': ch_axes(axes), 'worst': worst, 'id1_gap': id1_gap})
                    continue
            print(f'pose {index}: {pose}', flush=True)
            status = move_to(channel, pose, chunk=args.chunk,
                             tolerance=args.tolerance, id1_tolerance=args.id1_tolerance,
                             deadband=args.deadband, sink=sink)
            print(f'  status={status}', flush=True)
            if status == 'BUS_SILENT':
                (out_dir / 'aborted.json').write_text(json.dumps(
                    {'schema': 'episode_v2', 'aborted': 'bus_silent',
                     'at_pose': index, 'at': time.strftime('%Y-%m-%d %H:%M:%S')},
                    ensure_ascii=False, indent=1))
                break
            record(channel, out_dir, rows, f'pose{index}')
    print(f'done: {len(rows)} records in {out_dir}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
