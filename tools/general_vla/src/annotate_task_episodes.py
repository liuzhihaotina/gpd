#!/usr/bin/env python3
"""annotate_task_episodes.py — 给采集到的任务集反推阶段与目标位，并做验收门检查。

用法（在 tools/general_vla 下）：
  python3 src/annotate_task_episodes.py --data /home/dir/ws/tools/diffusion_grasp/data/episodes \
      --task-map task_map.json [--write] [--check]

task_map.json: {"<episode_id>": {"task": "place_side", "target_object": "green_block_30mm",
                                 "relation": "left"}, ...}
  --write 写 annotation.json 到每集目录
  --check 打印验收报表（逐任务集合格数、阶段缺失原因）

阶段判定全部由轨迹反推，不依赖采集时打的 tag。
"""
from __future__ import annotations
import argparse, csv, json, pathlib, sys
from pathlib import Path

sys.path.insert(0, '/home/dir/ws/tools/diffusion_grasp/scripts')
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import arm_kinematics as K  # noqa: E402
import grid_map as G        # noqa: E402

ORDER = ('2', '3', '4', '5', '6', '1')
CLOSE_RISE = 25
ID1_CLOSED = 450

REQUIRED = {
    'grasp': ['close', 'lift'],            # 旧 857 集：抓取-抬升，无放置
    'place_side': ['close', 'lift', 'transport', 'release'],
    'place_in': ['close', 'lift', 'transport', 'release_above_table'],
    'push_side': ['push'],
    'stack': ['close', 'lift', 'transport', 'release'],
    'handover_static': ['close', 'air_grasp', 'lift', 'release'],
}
OBJ_NOUN = {   # 物体名 → 自然名词（指令里说 "red block" 而不是 "red block 30mm"）
    'red_block_30mm': 'red block', 'wooden_block_40mm': 'wooden block',
    'blue_cuboid_30mm': 'blue cuboid', 'red_cylinder_30mm': 'red cylinder',
    'orange_55mm': 'orange', 'little_orange_45mm': 'little orange',
    'yellow_screwdriver_13mm': 'yellow screwdriver', 'scissors_18mm': 'scissors',
    'yellow_eraser_20mm': 'yellow eraser', 'pen_10mm': 'pen',
    'black_yarn_32mm': 'black yarn', 'hand_cream_30mm': 'hand cream',
    'medicine_bottle_26mm': 'medicine bottle', 'eye_cream_15mm': 'eye cream',
    'lip_balm_20mm': 'lip balm', 'lip_balm_18mm': 'lip balm', 'green_block_30mm': 'green block',
}


def noun(name: str | None) -> str:
    if not name:
        return 'object'
    if name in OBJ_NOUN:
        return OBJ_NOUN[name]
    import re as _re
    return _re.sub(r'_\d+mm$', '', name).replace('_', ' ')


INSTRUCTIONS = {
    'grasp': ['grasp the object on the table', 'pick up the {A} on the table',
              'grab the {A}'],
    'place_side': ['put the {A} on the left side of the {B}', 'place the {A} to the left of the {B}',
                   'move the {A} beside the {B} on the left'],
    'place_in': ['put the {A} in the {B}', 'place the {A} into the {B}', 'drop the {A} in the {B}'],
    'push_side': ['push the {A} to the left', 'slide the {A} to the left', 'nudge the {A} leftward'],
    'stack': ['stack the {A} on the {B}', 'put the {A} on top of the {B}'],
    'handover_static': ['take the {A} from the hand', 'grab the {A} from my hand'],
}


def fk_xyz(axes: dict):
    try:
        x, y, z, _, _ = K.fk({k: float(axes[k]) for k in ('3', '4', '5', '6')})
        return x * 1000, y * 1000, z * 1000
    except Exception:
        return None


def analyse(ep: Path) -> dict:
    steps = [json.loads(l) for l in (ep / 'steps.jsonl').open() if l.strip()]
    if len(steps) < 4:
        return {'error': 'too_few_steps', 'n': len(steps)}
    fk = [fk_xyz(s['axes']) for s in steps]
    id1 = [float(s['axes']['1']) for s in steps]
    # data/episodes 的每条是一步转移（state_t → action_{t+1}），最后一个状态的 ID1
    # 只出现在最后一条的 delta 里，序列里看不到。补一个"虚拟末状态"，否则最后一步
    # 松爪会被判成没松开（2026-12-14 实测：38 条记录末值 518，实际松到 311）。
    n_real = len(steps)
    last_d = steps[-1].get('delta') or {}
    if isinstance(last_d, dict) and last_d.get('1'):
        id1.append(float(steps[-1]['axes']['1']) + float(last_d['1']))
        fk.append(fk_xyz(steps[-1]['axes']))     # 松爪时手臂没动，位姿沿用最后一个

    # 夹持段：从第一次「ID1 ≥450 且连续几步保持 ≥400」开始（手动逐段闭爪会回弹，
    # 2026-12-14 实测 475→366→361→518；只看单步涨幅会把回弹当夹住）。
    # 夹持值取夹持段之后的最大值（不含后半段又去推/夹别的东西的高值）。
    close_i = None
    for i in range(len(id1) - 2):
        if id1[i] >= ID1_CLOSED and min(id1[i:i + 3]) >= 400:
            close_i = i
            break
    if close_i is None:
        close_i = next((i for i, v in enumerate(id1) if v >= ID1_CLOSED), None)
    release_i = None
    if close_i is not None:
        # 夹持值用「到当前步为止的历史峰值」：手动闭爪可能分多次（2026-12-17 实测
        # 454→470 一次、再敲 c 到 518 才夹实），只看 close_i 后 5 步的峰值会低估；
        # 松爪后又去推 B 的更高值（12-14 实测 412 松开后 581 推）在松开之后，不影响。
        running_max = id1[close_i]
        for i in range(close_i + 1, len(id1)):
            running_max = max(running_max, id1[i])
            # 松开要有持续性：本步和下一步都 ≤ 历史峰值-30（单步掉落不算）。
            # 2026-12-17 实测 211852：夹持 517 → 松到 463「只降 54」，夹爪已张开、木块放下，
            # 旧 60 阈值误判 missing:release。人工采集以操作员按 y 为准，阈值降到 30。
            nxt = id1[i + 1] if i + 1 < len(id1) else id1[i]
            if id1[i] <= running_max - 30 and nxt <= running_max - 30:
                release_i = i
                break

    ph = {}
    if close_i is not None:
        ph['close'] = close_i
        z0 = fk[close_i][2] if fk[close_i] else None
        lift_i = next((i for i in range(close_i, len(steps))
                       if fk[i] and z0 is not None and fk[i][2] - z0 >= 5), None)
        if lift_i:
            ph['lift'] = lift_i
        # 桌面抓取时 FK 指尖 z 实测 22–35 mm，所以阈值取 60 mm 才不误判
        if z0 is not None:
            ann_z = round(z0, 1)
            if z0 >= 60:
                ph['air_grasp'] = close_i          # 闭爪时已明显高于桌面 = 空中抓（接物）
        # transport 独立于 lift 判：从闭爪到释放之间，抓取点 xy 相对闭爪位是否走开 ≥15 mm
        end = release_i if release_i is not None else len(steps) - 1
        span = [i for i in range(close_i + 1, end + 1)
                if fk[i] and fk[close_i] and ((fk[i][0] - fk[close_i][0]) ** 2 +
                                              (fk[i][1] - fk[close_i][1]) ** 2) ** 0.5 >= 15]
        if span:
            ph['transport'] = [span[0], span[-1]]
        if release_i is not None:
            ph['release'] = release_i
            # 松爪之后夹爪又闭合 ≥100 pulse：不是"放置"，是又去夹/推别的东西
            # （2026-12-14 实测：放完 A 后用夹爪把 B 往前推了一截）。这条动作同样
            # 进训练数据，会把"放左侧"教成"放完再推 B"，必须整集剔除。
            after = id1[release_i + 1:]
            if after and (max(after) - id1[release_i]) >= 100:
                ph['reclose'] = release_i + 1 + int(after.index(max(after)))
            # 张爪本身不拍快照（place.py 在下降到位后开爪、再升起才拍），
            # 所以「松爪位姿」取释放前最后一个持物快照，而不是释放后那个（已升起）
            rp = max(close_i, release_i - 1)
            if rp >= n_real:
                rp = n_real - 1
            ph['release_pose_idx'] = rp
            if fk[rp] and fk[rp][2] >= 15:
                ph['release_above_table'] = rp        # 放进容器/叠放（松爪时高于桌面）
            zr = fk[rp][2] if fk[rp] else None
            if zr is not None and any(fk[i] and fk[i][2] >= zr + 10 for i in range(release_i, len(steps))):
                ph['retreat'] = True
    else:
        # push: 不闭爪，低位横移 ≥30 mm
        low = [i for i in range(len(steps)) if fk[i] and fk[i][2] <= 45]
        if low and fk[low[0]] and fk[low[-1]]:
            dx = abs(fk[low[-1]][0] - fk[low[0]][0])
            dy = abs(fk[low[-1]][1] - fk[low[0]][1])
            if max(dx, dy) >= 30:
                ph['push'] = [low[0], low[-1]]

    ann = {'phases': ph, 'steps': n_real, 'id1_start': id1[0], 'id1_end': id1[-1]}
    if close_i is not None and fk[close_i]:
        ann['close_z_mm'] = round(fk[close_i][2], 1)
    if fk[0]:
        ann['start_xyz_mm'] = [round(v, 1) for v in fk[0]]
    gi = close_i if close_i is not None else (ph.get('push') or [0])[0]
    ri = ph.get('release_pose_idx')
    if ri is None:
        ri = (ph.get('push') or [len(steps) - 1])[-1]
    if fk[gi]:
        ann['grasp_xy_mm'] = [round(fk[gi][0], 1), round(fk[gi][1], 1)]
    if fk[ri]:
        ann['target_xy_mm'] = [round(fk[ri][0], 1), round(fk[ri][1], 1)]
        ann['target_z_mm'] = round(fk[ri][2], 1)
    if 'grasp_xy_mm' in ann and 'target_xy_mm' in ann:
        ann['transfer_mm'] = [round(ann['target_xy_mm'][0] - ann['grasp_xy_mm'][0], 1),
                              round(ann['target_xy_mm'][1] - ann['grasp_xy_mm'][1], 1)]
    return ann


def missing_phases(task: str, ph: dict) -> list[str]:
    need = REQUIRED.get(task, [])
    return [k for k in need if k not in ph]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', type=Path, default=Path('/home/dir/ws/tools/diffusion_grasp/data/episodes'))
    ap.add_argument('--task-map', type=Path, required=True)
    ap.add_argument('--write', action='store_true')
    ap.add_argument('--ann-dir', type=Path,
                    default=Path('/home/dir/ws/tools/general_vla/data/annotations'),
                    help='标注输出目录（必须放在 data/episodes 之外：build_dataset.py 会 rmtree 重建它）')
    ap.add_argument('--in-place', action='store_true', help='额外在 episode 目录里也写一份（易被重建清掉）')
    ap.add_argument('--strict-relation', action='store_true',
                    help='关系校验不通过就剔除该集。默认只标记（以操作员肉眼判定为准），不剔除')
    ap.add_argument('--check', action='store_true')
    args = ap.parse_args()
    tm = json.loads(args.task_map.read_text())
    # success 以 index.csv 为准：build_dataset.py 不把 label.json 复制进 data/episodes/<id>/
    index_success: dict[str, bool] = {}
    idx_csv = args.data / 'index.csv'
    if idx_csv.exists():
        with idx_csv.open() as f:
            for r in csv.DictReader(f):
                if r.get('success') in ('True', 'False'):
                    index_success[r['id']] = r['success'] == 'True'

    rows = []
    for eid, meta in sorted(tm.items()):
        ep = args.data / eid
        if not ep.is_dir():
            rows.append({'id': eid, 'task': meta['task'], 'ok': False, 'why': 'missing_dir'})
            continue
        if eid in index_success:
            success = index_success[eid]
        else:
            lab = ep / 'label.json'
            success = json.loads(lab.read_text()).get('success') if lab.exists() else None
        ann = analyse(ep)
        if 'error' in ann:
            rows.append({'id': eid, 'task': meta['task'], 'ok': False, 'why': ann['error']})
            continue
        miss = missing_phases(meta['task'], ann['phases'])
        A = noun(meta.get('object_name') or meta.get('A'))
        Bn = noun(meta.get('target_object'))
        ann.update({'task': meta['task'], 'relation': meta.get('relation'),
                    'b_at': meta.get('b_at'),
                    'object_name': meta.get('object_name') or meta.get('A'),
                    'target_object': meta.get('target_object'),
                    'instruction': [t.format(A=A, B=Bn) for t in INSTRUCTIONS[meta['task']]]})
        # 关系校验：A 松爪点 vs B 位置（都在机器人 base 系）
        # B 优先从本集 HOME 腕图自动测（无需操作员填格名）；测不到才退回 b_at 格名
        b_auto = G.auto_b(ep, meta.get('target_object'))
        if b_auto and b_auto.get('xy_mm'):
            ann['b_xy_mm'] = b_auto['xy_mm']
            ann['b_source'] = b_auto['source']
            chk = G.check_relation_xy(meta['task'], ann.get('target_xy_mm'), b_auto['xy_mm'])
        else:
            chk = G.check_relation(meta['task'], ann.get('target_xy_mm'), meta.get('b_at'))
            if chk['ok'] is not None:
                ann['b_source'] = f"b_at={meta.get('b_at')}"
        ann['label_check'] = chk
        # 开跑时 A 是否已经在 B 左边（用 HOME 帧测红/绿块，规则：起始不该已满足）
        a0 = G.auto_obj(ep, meta.get('object_name'))
        b0 = G.auto_obj(ep, meta.get('target_object'))
        if a0 and b0 and a0.get('xy_mm') and b0.get('xy_mm'):
            dy0 = round(a0['xy_mm'][1] - b0['xy_mm'][1], 1)
            ann['start_check'] = {'a_xy': a0['xy_mm'], 'b_xy': b0['xy_mm'], 'dy_start_mm': dy0,
                                  'already_left': dy0 >= 60}   # 与放置带 60–80mm 同口径；斜着偏一点不算已在左边
        else:
            ann['start_check'] = None
        # 「左边」的第二个维度：与 B 同一深度（机器人 x 对齐）。只做提示，不判死。
        if ann.get('b_xy_mm') and ann.get('target_xy_mm'):
            ann['aligned_dx_mm'] = round(ann['target_xy_mm'][0] - ann['b_xy_mm'][0], 1)

        if args.write:
            args.ann_dir.mkdir(parents=True, exist_ok=True)
            (args.ann_dir / f'{eid}.json').write_text(json.dumps(ann, indent=1, ensure_ascii=False))
            if args.in_place:
                (ep / 'annotation.json').write_text(json.dumps(ann, indent=1, ensure_ascii=False))
        conflict = chk['ok'] is False
        reclose = 'reclose' in ann['phases']
        ok = bool(success) and not miss and not (conflict and args.strict_relation) and not reclose
        why = [] if ok else ([f'label_success={success}'] if not success else []) + \
                          ([f'missing:{",".join(miss)}'] if miss else [])
        if conflict:
            why = why + [f'关系冲突({"剔除" if args.strict_relation else "仅提示"}):{chk["reason"]}']
        if reclose:
            why = why + ['松爪后又闭合（ID1 升回夹持水平）——多余动作，整集剔除']
        rows.append({'id': eid, 'task': meta['task'], 'ok': ok, 'why': ';'.join(why),
                     'target_xy': ann.get('target_xy_mm'), 'transfer': ann.get('transfer_mm'),
                     'label_ok': {True: 'True', False: 'False', None: 'unverified'}[chk['ok']],
                     'dy_mm': chk.get('dy_mm'), 'dx_mm': ann.get('aligned_dx_mm'),
                     'dy_start': (ann.get('start_check') or {}).get('dy_start_mm')})

    out_csv = args.ann_dir.parent / 'task_annotation_report.csv'   # 不能放 data/episodes（会被 rmtree）
    ok_ids = [r['id'] for r in rows if r.get('ok')]
    (args.ann_dir.parent / 'task_ok_ids.txt').write_text('\n'.join(ok_ids) + ('\n' if ok_ids else ''))
    print(f'合格集 id 列表 → {args.ann_dir.parent / "task_ok_ids.txt"}（{len(ok_ids)} 集）')
    with out_csv.open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=['id', 'task', 'ok', 'why', 'target_xy', 'transfer',
                                          'label_ok', 'dy_mm', 'dx_mm', 'dy_start'])
        w.writeheader()
        for r in rows:
            w.writerow(r)
    print(f'report: {out_csv}')

    if args.check:
        import collections
        by = collections.defaultdict(lambda: [0, 0])
        for r in rows:
            by[r['task']][0] += 1
            by[r['task']][1] += 1 if r['ok'] else 0
        print(f"\n{'task':18s} {'合格式':>10s} {'总数':>6s}")
        gate_ok = True
        for t, (n, ok) in sorted(by.items()):
            print(f'{t:18s} {ok:10d} {n:6d}')
            if ok < 35:
                gate_ok = False
        n_unv = sum(1 for r in rows if r.get('label_ok') == 'unverified')
        n_bad = sum(1 for r in rows if r.get('label_ok') == 'False')
        mode = '剔除' if args.strict_relation else '仅提示，以肉眼判定为准'
        print(f'\n关系校验：通过 {sum(1 for r in rows if r.get("label_ok") == "True")}，'
              f'相反/不明确 {n_bad}（{mode}），未校验（测不到 B）{n_unv}')
        if n_unv:
            print('  说明：这些集没能自动测到 B（颜色不符/被遮挡），质量按操作员肉眼判定；'
                  '想独立复核可加 --strict-relation 或后续改用深度/探针定位')
        far = [r for r in rows if r.get('dx_mm') is not None and abs(r['dx_mm']) > 60]
        al = [r for r in rows if r.get('dy_start') is not None and r['dy_start'] >= 60]
        if al:
            print(f'  提示：{len(al)} 集开跑时 A 就已经在 B 左边（Δy≥30mm）——按规则不该采这些集')
        if far:
            print(f'  提示：{len(far)} 集落点与 B 深度没对齐（|Δx|>60mm）：'
                  + ', '.join(f"{r['id']}({r['dx_mm']:+.0f})" for r in far[:5]))
        print('\n验收门：每任务 ≥35 集合格；五类均有 ≥30 集')
        if not rows:
            print('GATE: FAIL —— 一集都没匹配到（批次 started_at 对不上，或本批没有合格集）')
            gate_ok = False
        else:
            print('GATE:', 'PASS' if gate_ok else 'FAIL')
        bad = [r for r in rows if not r['ok']][:8]
        if bad:
            print('\n不合格样例（前 8）：')
            for r in bad:
                print(f"  {r['id']:26s} {r['task']:16s} {r['why']}")


if __name__ == '__main__':
    main()
