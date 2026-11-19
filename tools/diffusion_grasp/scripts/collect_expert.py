#!/usr/bin/env python3
"""Collect training episodes with the probe expert (expert_any.py), one object per run.

Each episode: you place the object, the expert grasps and lifts it while snapshots
(image + pose + detection) are stored at key poses, puts it back down where it was,
opens, rises clear and returns HOME in one command (expert_any.place_back, run_episode),
and you confirm whether it held (the lift check is shown as a hint). If an episode does
not end at HOME with the jaws open, the batch stops and nothing else moves.
The detector session stays open for the whole batch (it takes ~18 s to start).

Stored under data/collect/<YYYYMMDD>/:
    episodes/<stamp>/   held (you answered y)          -> used by build_dataset.py
    rejected/<stamp>/   not gripped, or you answered n -> kept for the record, not trained on
An attempt that stopped at HOME without moving (object out of range, not visible...) is
discarded. Images are not in git.

Coverage: the calibrated u/v range (data/calib_reach/law.json) is split 3 x 3; before
each episode the counts of held episodes per cell are shown for this object and the
emptiest cell is suggested. Press p to see where the detector puts the object now.

Usage:
    python3 scripts/collect_expert.py --prompt "a wooden block" --object wooden_block_40mm \\
        --background plain --lighting normal --n 10
Extra options go to expert_any.py (e.g. --hold 30, --id2 500). --lift defaults to 30.
"""
from __future__ import annotations

import argparse
import json
import shutil
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, '/ws/tools/pure_vision_grasp/scripts')
import expert_any as E                                   # noqa: E402
import collect_manual as M                               # noqa: E402
from detect_client import make_detector                  # noqa: E402
from probe_any import DetectorChannel                    # noqa: E402

COLLECT = ROOT / 'data/collect'


def cells(law):
    (u0, u1), (v0, v1) = law['u_range'], law['v_range']
    du, dv = (u1 - u0) / 3, (v1 - v0) / 3
    return [(i, j, u0 + du * i, u0 + du * (i + 1), v0 + dv * j, v0 + dv * (j + 1)) for j in range(3) for i in range(3)]


def cell_of(law, u, v):
    for i, j, ua, ub, va, vb in cells(law):
        if ua - 1e-6 <= u <= ub + 1e-6 and va - 1e-6 <= v <= vb + 1e-6:
            return i, j
    return None


def coverage(law, obj):
    counts = {(i, j): 0 for i, j, *_ in cells(law)}
    for steps in COLLECT.glob('*/episodes/*/steps.jsonl'):
        meta = json.loads((steps.parent / 'meta.json').read_text())
        if meta.get('object') != obj:
            continue
        home = json.loads(steps.read_text().split('\n')[0])
        if home.get('u') is None or home.get('v') is None:
            continue           # manual episode without --prompt: no detection at HOME
        c = cell_of(law, home['u'], home['v'])
        if c:
            counts[c] += 1
    return counts


def show_coverage(law, obj):
    counts = coverage(law, obj)
    grid = {(i, j): (ua, ub, va, vb) for i, j, ua, ub, va, vb in cells(law)}
    print(f'\n已采到的成功集（{obj}），按 HOME 时的位置分 9 格（上=远，左=画面左）：')
    for j in range(3):
        print('   ' + '  '.join(f'u{grid[(i, j)][0]:3.0f}-{grid[(i, j)][1]:3.0f} v{grid[(i, j)][2]:3.0f}-{grid[(i, j)][3]:3.0f}: {counts[(i, j)]:2d}'
                             for i in range(3)))
    i, j = min(counts, key=lambda c: (counts[c], c[1], c[0]))
    ua, ub, va, vb = grid[(i, j)]
    print(f'建议下一个摆在 u≈{(ua + ub) / 2:.0f} v≈{(va + vb) / 2:.0f}（这一格目前 {counts[(i, j)]} 集）')


def preview(detector, prompt, law):
    tmp = COLLECT / '_preview'
    shutil.rmtree(tmp, ignore_errors=True)
    (tmp / 'frames').mkdir(parents=True)
    with DetectorChannel(detector, prompt, tmp) as ch:
        f = ch.call({'cmd': 'features'})
    shutil.rmtree(tmp, ignore_errors=True)
    if f.get('u') is None:
        print('  现在检测不到物体')
    else:
        c = cell_of(law, f['u'], f['v'])
        print(f'  现在 u={f["u"]:.0f} v={f["v"]:.0f} score={f["score"]}  ' + (f'在第 {c} 格' if c else '在标定范围外'))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--prompt', required=True, help='what the detector looks for, e.g. "a wooden block"')
    ap.add_argument('--object', required=True, help='your name for this object, stored per episode')
    ap.add_argument('--background', default='plain')
    ap.add_argument('--lighting', default='normal')
    ap.add_argument('--n', type=int, default=10, help='stop after this many held episodes')
    ap.add_argument('--detector', choices=('cloud', 'local'), default='cloud')
    args, rest = ap.parse_known_args()
    if '--lift' not in rest:
        rest += ['--lift', '30']
    ex_args = E.parse_args(['--prompt', args.prompt, '--detector', args.detector] + rest)
    if ex_args.dry_run or ex_args.no_law:
        sys.exit('collect_expert 需要标定公式且真跑：不要加 --dry-run / --no-law')
    law = json.loads(E.LAW.read_text())
    session = COLLECT / time.strftime('%Y%m%d')
    held = 0
    print(f'启动检测服务（约 20 s）…')
    with make_detector(args.detector) as detector:
        while held < args.n:
            show_coverage(law, args.object)
            key = input(f'摆好 {args.object}、机械臂在 HOME 后：回车=开始  p=先看位置  q=结束 > ').strip().lower()
            if key == 'q':
                break
            if key == 'p':
                preview(detector, args.prompt, law); continue

            stamp = time.strftime('%Y%m%d_%H%M%S')
            ep = session / 'pending' / stamp
            (ep / 'frames').mkdir(parents=True)
            (ep / 'meta.json').write_text(json.dumps({
                'schema': 'episode_v2', 'kind': 'expert', 'prompt': args.prompt, 'object': args.object,
                'background': args.background, 'lighting': args.lighting, 'started': stamp,
                'law_fitted_at': law.get('fitted_at'), 'expert_args': vars(ex_args)}, ensure_ascii=False, indent=1))
            def takeover(ch, rec, reason):
                print(f'\n!! 专家停下：{reason}')
                print('   人工接管这一集：3=280 4=+20（轴值）  z-8 x+5（mm）  c / c+15 闭爪  o 张爪  l 抬起  s 看状态')
                print('   y = 成功  n = 失败  q = 不保存；之后自动放回、张爪、回 HOME，继续下一集', flush=True)
                # stopped before the expert's HOME snapshot (object not seen, out of range...):
                # start like a manual episode, with the HOME snapshot and 'e' available
                started = (ep / 'steps.jsonl').exists() and (ep / 'steps.jsonl').stat().st_size > 0
                out = M.run_manual_episode(ch, rec, ex_args, law, takeover=started)
                if out['outcome'] != 'q' or out.get('closed_axes'):
                    M.finish(ch, rec, out.get('closed_axes'), ex_args)
                return {'gripped': out['outcome'] == 'y', 'id1': out.get('closed_id1'), 'released': True,
                        'takeover': reason, 'operator': out['outcome'], 'takeover_moves': out.get('moves')}

            try:
                result = E.run_episode(ex_args, detector, ep, record=True, takeover=takeover)
            except E.Abort as exc:
                result = {'gripped': False, 'aborted': str(exc)}
                print(f'!! 中止：{exc}')
            except Exception as exc:          # channel errors etc.: keep the batch alive, but stop and reset
                result = {'gripped': False, 'aborted': f'{type(exc).__name__}: {exc}'}
                print(f'!! 出错：{result["aborted"]}')

            snaps = [l for l in (ep / 'steps.jsonl').read_text().split('\n') if l] if (ep / 'steps.jsonl').exists() else []
            if len(snaps) <= 1:
                shutil.rmtree(ep)
                print('在 HOME 就停了，没有动作，不保存')
                continue                      # stopped at HOME before moving: nothing to reset
            else:
                if result.get('takeover'):
                    ans = {'y': 'y', 'n': 'n', 'q': 's'}[result['operator']]   # already answered in the REPL
                elif result.get('id1') is not None and result.get('id1') <= E.GRIPPED_MAX:
                    lc = result.get('lift_check') or {}
                    hint = {True: '（抬升检查：跟着抬起来了）', False: '（抬升检查：物体留在桌上）', None: '（抬升检查：判断不了）'}.get(lc.get('held'), '')
                    ans = ''
                    while ans not in ('y', 'n', 's'):
                        ans = input(f'抬起来、夹稳了吗？{hint} y=成功  n=失败  s=不保存 > ').strip().lower()
                else:
                    ans = 'n'
                if ans == 's':
                    shutil.rmtree(ep)
                    print('不保存')
                else:
                    src = ('expert_takeover_operator' if result.get('takeover') else
                           'expert_id1_lift_plus_operator' if result.get('id1') else 'expert_not_gripped')
                    label = {'success': ans == 'y', 'label_source': src, 'takeover': result.get('takeover'),
                             'takeover_moves': result.get('takeover_moves'),
                             'id1_closed': result.get('id1'), 'probe': result.get('probe'), 'aborted': result.get('aborted'),
                             'lift_check': result.get('lift_check'),
                             'background': args.background, 'labeled_at': time.strftime('%Y-%m-%d %H:%M:%S')}
                    (ep / 'label.json').write_text(json.dumps(label, ensure_ascii=False, indent=1))
                    bucket = session / ('episodes' if label['success'] else 'rejected')
                    bucket.mkdir(parents=True, exist_ok=True)
                    shutil.move(str(ep), str(bucket / stamp))
                    held += label['success']
                    print(f'保存到 {(bucket / stamp).relative_to(ROOT)}   本次已成功 {held}/{args.n}')

            if not result.get('returned_home'):
                print('!! 这一集没有走完"放回 → 松爪 → 回 HOME"，物体可能还在夹爪里或机械臂不在 HOME。停止采集，请人工处理后再开始')
                break
    pending = session / 'pending'
    if pending.exists() and not any(pending.iterdir()):
        pending.rmdir()
    print(f'结束，本次成功 {held} 集。重建训练集：python3 scripts/build_dataset.py')


if __name__ == '__main__':
    main()
