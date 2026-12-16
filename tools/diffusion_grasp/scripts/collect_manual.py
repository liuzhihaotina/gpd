#!/usr/bin/env python3
"""Manual (human-driven) episode collection for objects of any shape.

The expert (expert_any.py) assumes block-like objects: it judges a grip by
ID1 <= 509 (fails below ~27 mm), folds the wrist angle by 90 deg (picks the wide face
of a cuboid) and descends to a fixed closing height. Here you drive every step
yourself, and every step is stored as a snapshot (wrist image + pose + detection) in
the same episode format, so build_dataset.py turns your moves into training
transitions (source 'manual').

Commands at the prompt (several separated by spaces are run in order):
    3=280 4=+20     servo targets: absolute or +/- relative, axes 2..6; split into <= 60 sub-steps
    z-8 x+5 y-3     move the grasp point in mm, wrist pitch kept; split into <= 10 mm sub-steps
    p+5             change the wrist pitch by degrees, grasp point kept
    e               expert start: go to the hover pose the calibration law gives for the
                    object at HOME (needs --prompt), wrist turned as the expert would
    c               close until the jaws stop on something (target up to 560)
    c+15            close 15 pulse further (tighter, e.g. soft or thin objects)
    o               open wide (stepped)
    l / l+100       lift straight up 30 mm / 100 mm (wrist pitch adapts; stops at the top)
    pl=左下         put the held object down at a region (place.py, calibration law):
                    左上 上 右上 / 左 中 右 / 左下 下 右下 (上 = far), or pl=u,v
    s               show the current pose, grasp point and detection
    y / n           finish: success / failure -> save, then go HOME (no place-back:
                    the operator already released the object)
    q               discard the episode, then go HOME

Only the servo pulse range 0..1000 is checked (the operator watches the arm; no
envelope, table or per-command limits). Large commands run as sub-steps of <= 60 pulse / 10 mm, each
recorded as a snapshot.

Usage:
    python3 scripts/collect_manual.py --object yellow_screwdriver_13mm --prompt "a yellow screwdriver"
    python3 scripts/collect_manual.py --object mug --background fabric --lighting dim --n 5
Without --prompt nothing is detected; frames and poses are still recorded, 'e' is off.
Data: data/collect/<YYYYMMDD>/{episodes,rejected}/<stamp>/ (images not in git).
"""
from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, '/ws/tools/pure_vision_grasp/scripts')
import arm_kinematics as K                               # noqa: E402
import expert_any as E                                   # noqa: E402
from detect_client import make_detector                  # noqa: E402
from probe_any import DetectorChannel                    # noqa: E402
from run_recorded_sequence import ENVELOPE, read_axes    # noqa: E402

COLLECT = ROOT / 'data/collect'
SUB_SERVO = 60           # larger commands are split into sub-steps of at most this ...
SUB_MM = 10.0            # ... or this many mm; each sub-step is checked and recorded
CLOSE_MAX = 660          # fully closed per 舵机值变化参考.md (servo 1 physical limit)


class NullDetector:
    """Stands in when no --prompt is given: frames are saved, nothing is detected."""

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        pass

    def detect(self, image, prompt):
        return {'u': None, 'v': None, 'w': None, 'y_top': None, 'y_bot': None, 'score': None,
                'box': None, 'seconds': 0.0}

    def segment(self, image, box):
        raise RuntimeError('no detector')


def safe(pose, cur=None):
    """Only the hardware pulse range 0..1000 (the step server refuses anything else).
    The operator watches the arm: no envelope, table or step limits here."""
    for k, v in pose.items():
        if not 0 <= v <= 1000:
            return f'ID{k}={v} 超出舵机量程 0-1000'
    return None


def flex_ik(x, y, z, pitch, window=30, step=1.0):
    """IK at ``pitch``, else the nearest pitch within +/- ``window`` deg that is reachable.
    With the arm nearly straight (episode 20261103_142448: ID4 606, reach 285 mm) a lift at
    constant pitch is beyond L1 + L2; tilting the gripper a few degrees makes it reachable."""
    for k in range(int(window / step) + 1):
        for sgn in ((1,) if k == 0 else (-1, 1)):
            pose = K.ik(x, y, z, pitch + sgn * k * step)
            if pose is not None and all(0 <= v <= 1000 for v in pose.values()):
                return pose, pitch + sgn * k * step
    return None, None


def read_id1(ch, tries=3, wait=0.3):
    """ID1 with retries. The bus goes silent now and then (missing_axis) and `state`
    then comes back without axes; 2026-11-25 23:31 that None crashed the collector
    exactly at the close command, losing an otherwise good episode."""
    for _ in range(max(1, tries)):
        reply = ch.call({'cmd': 'state'})
        axes = (reply or {}).get('axes') if isinstance(reply, dict) else None
        if axes and axes.get('1') is not None:
            return int(axes['1'])
        time.sleep(wait)
    return None


def close_until_stop(ch, limit=CLOSE_MAX):
    """Close in 50-pulse steps up to ``limit``.

    Stops only after TWO consecutive sub-10-pulse steps, because one dead step is usually a
    dropped servo command, not the object: 2026-11-27 05:06 the jaws sat at 488 for a whole
    episode (`闭爪 488 → 488（目标 538）`) and the collector recorded an empty grasp as if the
    jaws had hit something. On the first stall the same target is re-sent once before the
    call is made. Returns the read-back ID1 (None when the bus stays silent).
    """
    now = read_id1(ch)
    if now is None:
        print('    !! 总线静默（读不到 ID1），闭爪中止；本集不会记录闭爪', flush=True)
        return None
    stalls = 0
    for _ in range(16):
        target = min(limit, now + 50)
        if target <= now:
            break
        got = E.reply_id1(ch, ch.call({'cmd': 'open', 'to': target, 'tolerance': 22}))
        if got is None:
            return None
        print(f'    闭爪 {now} → {got}（目标 {target}）', flush=True)
        if got - now < 10:
            stalls += 1
            if stalls >= 2:
                print('    连续两步没动，判定夹到物体', flush=True)
                return got
            print('    这一步没动（多半是舵机没执行），重发同一目标', flush=True)
            got = E.reply_id1(ch, ch.call({'cmd': 'open', 'to': target, 'tolerance': 12}))
            if got is None:
                return None
            print(f'    重发 → {got}（目标 {target}）', flush=True)
            if got - now < 10:
                stalls += 1
                if stalls >= 2:
                    print('    重发后仍没动，判定夹到物体', flush=True)
                    return got
            else:
                stalls = 0
        else:
            stalls = 0
        now = got
    return now


def expert_hover(ch, f_home, prompt_law):
    """Hover pose (and ID2) the calibration law gives for the HOME detection."""
    law = prompt_law
    if f_home.get('u') is None:
        raise E.Abort('HOME 时没有检测到物体，不能用 e')
    (tx, ty), pitch, poses = E.law_poses(law, f_home['u'], f_home['v'], [E.HOVER_DZ], features=f_home)
    id2 = 500
    try:
        from PIL import Image
        seg = ch.detector.segment(Image.open(ch.run_dir / 'frames' / f_home['_frame']), f_home['box'])
        theta, _ = E.object_angle_image(seg['contour']) if seg.get('contour') else (None, None)
        if theta is not None:
            id2 = E.id2_from_law(law, theta, f_home['u'], f_home['v']) or 500
    except Exception as exc:
        print(f'  （朝向估计失败：{exc}，ID2 保持 500）')
    return poses[0][1], id2


def run_manual_episode(ch, rec, args, law, takeover=False):
    """REPL until y / n / q. Returns {'outcome': 'y'|'n'|'q', 'closed_axes': ..., ...}.

    ``takeover``: the expert stopped mid-episode and its snapshots are already in ``rec``;
    start from the current pose without a new snapshot (it would only repeat the expert's
    last one as a zero move). 'e' needs the HOME frame and is off then."""
    axes, why = read_axes(ch)
    if axes is None:
        raise E.Abort(f'读不到位形：{why}')
    if takeover:
        f_home = None
        x, y, z, _, pt = K.fk(axes)
        print(f'人工接管：位形 {axes}  抓取点 x={x * 1000:.0f} y={y * 1000:.0f} z={z * 1000:.0f} mm 朝向 {pt:.0f}°')
    else:
        f = ch.call({'cmd': 'features'})
        f['_frame'] = ch.last_frame
        rec.snap(ch, 'home', f, axes=axes)
        f_home = dict(f)
        print(f'HOME：位形 {axes}  物体 u={f.get("u")} v={f.get("v")} w={f.get("w")}')
        if not ch.last_frame:            # 腕部相机偶发没出图：等 1s 再要一帧
            time.sleep(1.0)
            f = ch.call({'cmd': 'features'})
            f['_frame'] = ch.last_frame
            if ch.last_frame:
                rec.snap(ch, 'home', f, axes=axes); f_home = dict(f)
        if ch.last_frame:
            print(f'  HOME 画面：{(ch.run_dir / "frames" / ch.last_frame).resolve()}')
        else:
            # 腕部相机没出图：整集都不能用（没有画面就没有训练样本）
            print('  !! 腕部相机这一集没有帧（总线静默/timeout）')
            print('     本集作废：请先修相机再采：')
            print('       容器内 ros2 topic hz /depth_cam/rgb/image_raw   # 应 >0 Hz')
            print('       不通则在容器重启：nohup ros2 launch peripherals depth_camera.launch.py &')
            raise E.Abort('腕部相机无帧')
    if not takeover and getattr(args, 'target_object', None):
        # 开跑前提示起点关系（HOME 腕图 HSV 测 A/B）。只提示不拦截：肉眼仍是权威。
        try:
            sys.path.insert(0, '/ws/tools/general_vla/src')
            import grid_map as G                              # noqa: E402
            a0 = G.auto_obj(rec.run_dir, args.object)
            b0 = G.auto_obj(rec.run_dir, args.target_object)
            if a0 and b0 and a0.get('xy_mm') and b0.get('xy_mm'):
                dy0 = a0['xy_mm'][1] - b0['xy_mm'][1]
                msg = f'起点检测（仅提示）：A−B Δy={dy0:+.0f} mm（左为正）'
                if dy0 >= 60:
                    msg += ' —— A 似乎已在 B 左边，按规则不该开这集；摆位确认后再走（q 可弃）'
                print('  ' + msg, flush=True)
        except Exception as exc:                              # noqa: BLE001
            print(f'  （起点检测没跑成，不影响采集：{type(exc).__name__}: {exc}）', flush=True)
    closed_axes, closed_id1, n_moves = None, None, 0
    if takeover and int(axes['1']) > 400:     # jaws already closed on something when the expert stopped
        closed_axes, closed_id1 = dict(axes), int(axes['1'])
    placed = None

    def after_move(tag):
        nonlocal n_moves
        n_moves += 1
        prev_frame = ch.last_frame
        f2 = ch.call({'cmd': 'features'})
        if ch.last_frame == prev_frame:   # NO_FRAME：旧帧会被当成本步，先重试一次
            time.sleep(0.5)
            f2 = ch.call({'cmd': 'features'})
        a = read_axes(ch)[0]
        # 这一步机械臂已经动了，只是没读回来/没出图。直接废集太浪费（2026-12-16 前经常
        # 因一次总线静默丢整集）：问操作员，回车重试记录，q 才弃集。
        while a is None or ch.last_frame == prev_frame:
            why = '读不到位形（总线静默）' if a is None else '腕部相机没出新帧'
            ans = input(f'  !! {why}。这一步已执行但没记录。回车=重试记录  q=弃集> ').strip().lower()
            if ans == 'q':
                raise E.Abort(why)
            f2 = ch.call({'cmd': 'features'})
            a = read_axes(ch)[0]
        rec.snap(ch, tag, f2, axes=a)
        x, y, z, _, pt = K.fk(a)
        print(f'  → 位形 2={a["2"]} 3={a["3"]} 4={a["4"]} 5={a["5"]} 6={a["6"]} 1={a["1"]}  '
              f'抓取点 x={x * 1000:.0f} y={y * 1000:.0f} z={z * 1000:.0f} mm 朝向 {pt:.0f}°  '
              f'物体 u={f2.get("u")} w={f2.get("w")}', flush=True)
        print(f'    画面：{(ch.run_dir / "frames" / ch.last_frame).resolve()}', flush=True)

    def go(pose, tag):
        """One checked sub-step. Returns False when refused."""
        a0 = read_axes(ch)[0] or {}
        why = safe(pose, {k: int(a0[k]) for k in pose if k in a0})
        if why:
            print(f'  !! 拒绝：{why}')
            return False
        # all axes in one apply (ID2 included), so they move at the same time
        E.apply_to(ch, rec, {k: pose[k] for k in ('2', '3', '4', '5', '6') if k in pose}, rounds=4)
        after_move(tag)
        return True

    def go_servo(cur, target, tag):
        """Linear interpolation in servo space, <= SUB_SERVO per axis per sub-step."""
        arm = [k for k in ('2', '3', '4', '5', '6') if k in target]
        n = max(1, -(-max(abs(target[k] - cur[k]) for k in arm) // SUB_SERVO))
        for i in range(1, n + 1):
            if not go({k: round(cur[k] + (target[k] - cur[k]) * i / n) for k in arm}, tag):
                return False
        return True

    def go_cart(a, dx, dy, dz, dpitch, tag):
        """Straight line of the grasp point, <= SUB_MM (and <= 5 deg) per sub-step."""
        x, y, z, _, pt = K.fk(a)
        n = max(1, int(-(-max(abs(dx), abs(dy), abs(dz)) * 1000 // SUB_MM)), int(-(-abs(dpitch) // 5)))
        id2 = int(a['2'])
        shift = 0.0                     # pitch change forced by reach, carried to later steps
        for i in range(1, n + 1):
            f = i / n
            want = pt + dpitch * f + shift
            pose, used = flex_ik(x + dx * f, y + dy * f, z + dz * f, want)
            if pose is None:
                print('  !! 够不到这个位置（朝向 ±30° 内都不行）'); return False
            if abs(used - want) > 0.1:
                print(f'    臂快伸直了，保持朝向够不到：朝向 {want:.0f}° → {used:.0f}°', flush=True)
                shift += used - want
            if not go({**pose, '2': id2}, tag):
                return False
        return True

    while True:
        line = input('指令（3=280 z-8 e c o l pl=左下 r s y n q，可连写）> ').strip()
        if not line:
            continue
        # consecutive k=v tokens form one simultaneous move: '5=430 4=770 2=140' moves the
        # three axes together instead of one after the other
        toks, servo = [], []
        for tok in line.split():
            if re.fullmatch(r'[2-6]=[+-]?\d+', tok):
                servo.append(tok)
                continue
            if servo:
                toks.append(' '.join(servo)); servo = []
            toks.append(tok)
        if servo:
            toks.append(' '.join(servo))
        for tok in toks:
            a = read_axes(ch)[0]
            if a is None:
                print('  !! 读不到位形，稍后再试'); break
            cur = {k: int(a[k]) for k in ('1', '2', '3', '4', '5', '6')}
            m_servo = re.fullmatch(r'[1-6]=[+-]?\d+(?: [1-6]=[+-]?\d+)*', tok)
            m_cart = re.fullmatch(r'([xyzp])([+-]\d+(?:\.\d+)?)', tok)
            m_close = re.fullmatch(r'c(?:\+(\d+))?', tok)
            m_lift = re.fullmatch(r'l(?:\+(\d+))?', tok)
            if m_servo:
                # ID1 (open) is sent its own way by collect_manual; ID2-6 go via go_servo
                id1_toks = [kv for kv in tok.split() if kv.startswith('1=')]
                other = [kv for kv in tok.split() if not kv.startswith('1=')]
                target = dict(cur)
                for kv in other:
                    k, sign, val = re.fullmatch(r'([2-6])=([+-]?)(\d+)', kv).groups()
                    val = int(val)
                    target[k] = target[k] + val if sign == '+' else target[k] - val if sign == '-' else val
                if other and not go_servo(cur, target, 'manual'):
                    break
                for kv in id1_toks:
                    k, sign, val = re.fullmatch(r'(1)=([+-]?)(\d+)', kv).groups()
                    val = int(val)
                    want = cur['1'] + val if sign == '+' else cur['1'] - val if sign == '-' else val
                    got = E.reply_id1(ch, ch.call({'cmd': 'open', 'to': min(CLOSE_MAX, want), 'tolerance': 40}))
                    if got is None:
                        print('  !! 闭爪结果读不到'); break
                    print(f'  ID1 {cur["1"]} → {got}（目标 {want}）', flush=True)
                    if got > cur['1'] + 10:          # closed further: this is now the grip
                        _ax, _ = read_axes(ch)            # 总线静默时是 (None, None)
                        closed_axes, closed_id1 = (dict(_ax) if _ax else None), got
                    elif got < cur['1'] or (closed_id1 is not None and want <= closed_id1 - 60):
                        # 松开了：比夹持值松 60 pulse 以上即可。
                        # 2026-12-15 实测：1=440 时回读还是 499（舵机在半路），只判 got
                        # 会漏判 → 收尾又"放回"一次把木块拖走。所以同时看目标值 want。
                        closed_axes = None
                    cur['1'] = got
                    after_move('after_close' if closed_axes else 'manual')
            elif m_cart:
                axis, d = m_cart.group(1), float(m_cart.group(2))
                mm = d / 1000
                if not go_cart(a, mm if axis == 'x' else 0, mm if axis == 'y' else 0, mm if axis == 'z' else 0,
                               d if axis == 'p' else 0, 'manual'):
                    break
            elif tok == 'e':
                if not args.prompt or law is None:
                    print('  !! 需要 --prompt 和标定公式'); break
                if f_home is None:
                    print('  !! 接管时不能用 e（没有这一集的 HOME 检测），请直接给轴值或 x/y/z'); break
                try:
                    hover, id2 = expert_hover(ch, f_home, law)
                except E.Abort as exc:
                    print(f'  !! {exc}'); break
                path = E.cartesian_path(a, hover)
                if path is None:
                    print('  !! 到专家悬停点的路径不可行'); break
                if E.open_wide(ch, args.open_to) is None:
                    print('  !! 张爪没到位'); break
                for wp in path:
                    E.apply_to(ch, rec, wp, rounds=3)
                print(f'  专家悬停点，转腕到 ID2={id2}')
                E.apply_to(ch, rec, {'2': id2}, tol={'2': 6})
                after_move('expert_hover')
            elif m_close:
                if m_close.group(1):
                    now = int(a['1'])
                    target = min(CLOSE_MAX, now + int(m_close.group(1)))
                    got = E.reply_id1(ch, ch.call({'cmd': 'open', 'to': target, 'tolerance': 40}))
                else:
                    got = close_until_stop(ch)
                _ax, _ = read_axes(ch)                    # 总线静默时是 (None, None)
                closed_axes, closed_id1 = (dict(_ax) if _ax else None), got
                if got is None:
                    print('  !! 闭爪结果没读到（总线静默），本步只存帧', flush=True)
                print(f'  闭爪 → ID1={got}')
                after_move('after_close')
            elif tok == 'o':
                got = E.open_wide(ch, args.open_to)
                print(f'  张爪 → ID1={got}')
                closed_axes = None
                after_move('open')
            elif m_lift:
                # lift: keep x/y (object stays over the same table spot), go up dz mm.
                # Pitch is free: at each step take the pitch closest to the current one that
                # IK reaches (+/-90 deg), so the arm folds back instead of refusing near full
                # reach. Stops at the highest reachable point and says so.
                dz = int(m_lift.group(1) or 30)
                x, y, z, _, pt = K.fk(a)
                n = max(1, int(-(-dz // 10)))
                for i in range(1, n + 1):
                    zi = z + dz * i / (n * 1000)
                    pose, used = flex_ik(x, y, zi, pt, window=90, step=2.0)
                    if pose is None:
                        print(f'  到顶了：抓取点最高到 z={(zi - dz / (n * 1000)) * 1000:.0f} mm'); break
                    pt = used
                    E.apply_to(ch, rec, {**pose, '2': cur['2']}, rounds=4)
                    after_move('after_lift')
            elif tok.startswith('pl='):
                import place as PL
                tgt = tok[3:]
                if ',' in tgt:
                    tgt = tuple(float(t) for t in tgt.split(','))
                elif tgt not in PL.REGIONS:
                    print(f'  ?? 区域 {tgt!r}，可选：{" ".join(PL.REGIONS)} 或 u,v'); break
                if law is None:
                    print('  !! 没有标定公式'); break
                z_grip = K.fk(closed_axes)[2] if closed_axes else None
                try:
                    res = PL.place_at(ch, rec, tgt, z_grip, args.open_to, law)
                except E.Abort as exc:
                    print(f'  !! {exc}'); break
                closed_axes = None             # released: finish must not put it back again
                placed = res
                after_move('placed')
            elif tok in ('r', 'rr'):
                # 显式声明"已松开"（收尾不再放回）。r 会先核对实际 ID1：
                # 夹爪还闭合着就拒绝（2026-12-14 实测：放完又闭爪去推 B，r 误报已松开）。
                cur1 = read_id1(ch)
                still_closed = (cur1 is not None and closed_id1 is not None
                                and abs(int(cur1) - int(closed_id1)) < 60)
                if closed_axes is None:
                    print('  （本来就没夹着，r 无副作用）')
                elif still_closed and tok == 'r':
                    print(f'  !! 夹爪还闭合着（当前 ID1={cur1}，原夹持 {closed_id1}）——没有松开')
                    print('     真松开了再敲 r；确实要跳过"放回"用 rr')
                else:
                    tag = '强制' if tok == 'rr' else ''
                    print(f'  {tag}声明已松开（原夹持 {closed_id1}，当前 ID1={cur1}），收尾将直接回 HOME')
                    closed_axes, closed_id1 = None, None
            elif tok == 's':
                x, y, z, _, pt = K.fk(a)
                f2 = ch.call({'cmd': 'features'})
                print(f'  位形 {a}  抓取点 x={x * 1000:.0f} y={y * 1000:.0f} z={z * 1000:.0f} mm 朝向 {pt:.0f}°  '
                      f'物体 u={f2.get("u")} v={f2.get("v")} w={f2.get("w")} score={f2.get("score")}')
            elif tok in ('y', 'n', 'q'):
                return {'outcome': tok, 'closed_axes': closed_axes, 'closed_id1': closed_id1, 'moves': n_moves,
                        'placed': placed}
            else:
                print(f'  ?? 不认识 {tok!r}'); break


def finish(ch, rec, closed_axes, args, closed_id1=None):
    """Put a held object back where it was closed on, open, rise; HOME follows outside.

    Own version of expert_any.place_back without its envelope/table checks: rising
    vertically from a low grip often needs ID3 below 145 (episode 20261102_234206: grip
    ID3 161, the 40 mm rise needs ID3 49), which place_back refused and then aborted
    before HOME. The operator watches; only IK reachability is required."""
    a = read_axes(ch)[0]
    if closed_axes and closed_id1 is not None and a is not None \
            and int(a.get('1', closed_id1)) <= int(closed_id1) - 20:
        # 夹爪比夹持值松了 20+ → 物体已放开/已放置，不能再"放回"（2026-12-16 案例：
        # 松爪只降到 470（夹持 517，差 47），旧 60 阈值漏判 → y 后放回把已放好的集毁了）
        print(f'  （当前 ID1={a["1"]} 比夹持值 {closed_id1} 松了 20+，跳过放回）', flush=True)
        closed_axes = None
    ref = closed_axes or a
    if ref is None:                      # bus silent and no recorded closure: cannot place back
        print('  ?? 读不到位形、也没有闭爪位形，跳过放回与升起，只张爪', flush=True)
        try:
            print(f'张爪 → ID1={E.open_wide(ch, args.open_to)}', flush=True)
        except Exception as exc:
            print(f'  !! 张爪失败：{type(exc).__name__}: {exc}', flush=True)
        return
    x, y, z, _, pt = K.fk(ref)
    if closed_axes:
        print('放回：分三段回到夹取时的位形（不越过、不加力）', flush=True)
        for i, dz in enumerate((0.020, 0.010, 0.0), 1):
            wp = K.ik(x, y, z + dz, pt)
            if wp is None:
                continue
            got = E.apply_to(ch, rec, {**wp, '2': int(closed_axes['2'])}, label=f'放回 {i}/3')
            if got is None or not all(abs(int(got[k]) - int(wp[k])) <= 15 for k in ('3', '4', '5', '6')):
                break                  # blocked (object touched down early): stop descending
    got = E.open_wide(ch, args.open_to)
    print(f'张爪 → ID1={got}', flush=True)
    for dz in E.CLEAR_DZ:
        up = K.ik(x, y, z + dz, pt)
        if up:
            got = E.apply_to(ch, rec, up, rounds=6)
            if got:
                _fk = K.fk(got)
                z_txt = f'{_fk[2] * 1000:.0f} mm' if _fk else 'FK 算不出'
                print(f'松爪后竖直升起 +{dz * 1000:.0f} mm → z={z_txt}', flush=True)
            return
    print('  （竖直升起的位形算不出，直接回 HOME）', flush=True)


def immediate_check(bucket_dir, stamp, args):
    """刚按 y 保存就验这一集（仅提示，不拦截、不写正式报表）。

    返工大头是"几小时后跑 22 才发现这集不合格，现场早变了"。这里当场报
    缺阶段/关系/起点/松爪后又闭爪，现场还在就能立刻补采。"""
    import tempfile
    import csv as _csv
    GV = Path('/ws/tools/general_vla')
    rel = {'place_side': 'left', 'place_in': 'in', 'push_side': 'push_left',
           'stack': 'on', 'handover_static': 'from_hand'}
    try:
        with tempfile.TemporaryDirectory(prefix='epcheck_') as td:
            td = Path(td)
            (td / 'ann').mkdir()
            mp = td / 'map.json'
            mp.write_text(json.dumps({stamp: {
                'task': args.task, 'object_name': args.object,
                'target_object': args.target_object if args.target_object not in (None, '-') else None,
                'b_at': None, 'relation': rel.get(args.task)}}, ensure_ascii=False))
            r = subprocess.run(
                [sys.executable, str(GV / 'src/annotate_task_episodes.py'),
                 '--data', str(bucket_dir), '--task-map', str(mp), '--check',
                 '--ann-dir', str(td / 'ann')],
                capture_output=True, text=True, timeout=180)
            rep = td / 'task_annotation_report.csv'
            if rep.exists():
                for row in _csv.DictReader(rep.open()):
                    if row['id'] == stamp:
                        ok = row['ok'] == 'True'
                        line = (f'  即时校验：{"合格" if ok else "不合格"}  '
                                f'关系={row["label_ok"]} 落点Δy={row["dy_mm"]} 起点Δy={row["dy_start"]}')
                        if row['why']:
                            line += f'  原因：{row["why"]}'
                        print(line, flush=True)
                        if not ok:
                            print('  （现场还在：可立刻重采一集；本集已入库，22 会按同口径处理）', flush=True)
                        return
            print(f'  （即时校验没出结果：{(r.stderr or r.stdout).strip()[-200:]}）', flush=True)
    except Exception as exc:                                  # noqa: BLE001
        print(f'  （即时校验没跑成，不影响保存：{type(exc).__name__}: {exc}）', flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--object', required=True, help='your name for this object, stored per episode')
    ap.add_argument('--prompt', help='English description for the detector (enables detection and e)')
    ap.add_argument('--background', default='plain')
    ap.add_argument('--lighting', default='normal')
    ap.add_argument('--n', type=int, default=10, help='stop after this many successful episodes')
    ap.add_argument('--open-to', type=int, default=180)
    ap.add_argument('--detector', choices=('cloud', 'local'), default='cloud')
    ap.add_argument('--save-ext', action='store_true',
                    help='每个快照同时存 D435i 外视角 + 对齐深度（cam_high 与计划 B 的深度槽都要）')
    ap.add_argument('--task', help='任务名（place_side 等）：给了就在每集保存后即时校验（仅提示）')
    ap.add_argument('--target-object', help='B 参照物名：开跑前从 HOME 腕图提示起点 Δy（仅提示，不拦截）')
    args = ap.parse_args()
    law = json.loads(E.LAW.read_text()) if E.LAW.exists() else None
    session = COLLECT / time.strftime('%Y%m%d')
    ok = 0
    det_ctx = make_detector(args.detector) if args.prompt else NullDetector()
    if args.prompt:
        print('启动检测服务（约 20 s）…')
    with det_ctx as detector:
        hook = os.environ.get('PRE_EPISODE_HOOK')
        while ok < args.n:
            key = input(f'\n摆好 {args.object}、机械臂在 HOME 后：回车=开始  q=结束（已成功 {ok}/{args.n}）> ').strip().lower()
            if key == 'q':
                break
            if hook:
                hr = subprocess.run(['bash', '-lc', hook])
                if hr.returncode != 0:
                    print('  !! 每集前自检未通过（见上），这一集不开始；修好后重新回车', flush=True)
                    continue
            stamp = time.strftime('%Y%m%d_%H%M%S')
            ep = session / 'pending' / stamp
            (ep / 'frames').mkdir(parents=True)
            (ep / 'meta.json').write_text(json.dumps({
                'schema': 'episode_v2', 'kind': 'manual', 'prompt': args.prompt, 'object': args.object,
                'background': args.background, 'lighting': args.lighting, 'started': stamp,
                'law_fitted_at': (law or {}).get('fitted_at')}, ensure_ascii=False, indent=1))
            rec = E.Recorder(ep, save_ext=getattr(args, 'save_ext', False))
            result, home_ok = None, False
            try:
                with DetectorChannel(detector, args.prompt or '', ep) as ch:
                    # 人工采集不做任何"夹着/松开"的程序判断：操作员按 y/n 就代表已经放好。
                    # 不再调 finish() 放回（旧逻辑按 ID1 阈值猜，470 vs 517 漏判 → 把已放好的集搞废）。
                    result = run_manual_episode(ch, rec, args, law)
                rec.close()
                print('回 HOME（reset_after_grasp.sh）', flush=True)
                # 人工采集：--manual 跳过单独张爪门槛；HOME 命令仍带 ID1=300（复原夹爪）
                home_ok = subprocess.run(['bash', str(E.RESET), '--manual']).returncode == 0
            except (E.Abort, KeyboardInterrupt) as exc:
                rec.close()
                try:
                    (ep / 'README.md').write_text(
                        f'# 中止集 {stamp}\n\n- 时间：{time.strftime("%Y-%m-%d %H:%M:%S")}\n'
                        f'- 原因：{exc or type(exc).__name__}\n- 处理：留在 pending/ 供追溯，不进训练\n', encoding='utf-8')
                except Exception:                             # noqa: BLE001
                    pass
                print(f'!! 中止：{exc}。本集留在 {ep.relative_to(ROOT)}（已写 README.md）')
                if input('回 HOME？回车=回  n=不回（人工处理）> ').strip().lower() != 'n':
                    subprocess.run(['bash', str(E.RESET)])
                continue
            if result['outcome'] == 'q':
                shutil.rmtree(ep)
                print('不保存')
            else:
                label = {'success': result['outcome'] == 'y', 'label_source': 'manual_operator',
                         'id1_closed': result.get('closed_id1'), 'moves': result.get('moves'),
                         'placed': result.get('placed'),
                         'background': args.background, 'labeled_at': time.strftime('%Y-%m-%d %H:%M:%S')}
                (ep / 'label.json').write_text(json.dumps(label, ensure_ascii=False, indent=1))
                bucket = session / ('episodes' if label['success'] else 'rejected')
                bucket.mkdir(parents=True, exist_ok=True)
                shutil.move(str(ep), str(bucket / stamp))
                ok += label['success']
                print(f'保存到 {(bucket / stamp).relative_to(ROOT)}（{result.get("moves")} 步）')
                if getattr(rec, 'save_ext', False) and getattr(rec, 'ext_fail', 0):
                    print(f'  !! 外视角/深度有 {rec.ext_fail} 个快照没存上'
                          f'（cam_high/深度槽会缺）——这集是否可用请斟酌', flush=True)
                if args.task and label['success']:
                    immediate_check(bucket, stamp, args)
            if not home_ok:
                print('!! 回 HOME 的读回校验没通过（不自动停止）——机械臂可能没归位，'
                      '看下位形，手动复位后再开始下一集')
    pending = session / 'pending'
    if pending.exists() and not any(pending.iterdir()):
        pending.rmdir()
    print(f'结束，本次成功 {ok} 集。重建训练集：python3 scripts/build_dataset.py')


if __name__ == '__main__':
    main()
