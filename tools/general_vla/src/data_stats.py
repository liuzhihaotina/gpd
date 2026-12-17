#!/usr/bin/env python3
"""data_stats.py — 统计数据集分布，生成可维护的《数据分布》文档。

用法:
    python3 src/data_stats.py            # 打印 + 写 docs/plan/40_多样任务采集/数据分布.md
    python3 src/data_stats.py --print    # 只打印

数据源（只读）:
    diffusion_grasp/data/episodes/index.csv       全部训练集索引
    diffusion_grasp/data/episodes/<id>/steps.jsonl 每步转移
    general_vla/data/annotations/<id>.json        阶段/目标位/关系校验（任务集）
    general_vla/data/task_annotation_report.csv  22 生成的逐集验收结果
"""
from __future__ import annotations
import argparse, collections, csv, json, statistics as st
from pathlib import Path

import sys
sys.path.insert(0, str(Path(__file__).resolve().parent))
import print_task_card as CARD   # 任务定义（指令模板/摆场/按键/判据）同一来源

DG = Path('/home/dir/ws/tools/diffusion_grasp')
GV = Path('/home/dir/ws/tools/general_vla')
IDX = DG / 'data/episodes/index.csv'
ANN = GV / 'data/annotations'
OUT = GV / 'docs/plan/40_多样任务采集/数据分布.md'

CELL_U = (106, 580)      # law.json 的 u_range / v_range
CELL_V = (74, 383)
CELL_NAMES = [['左上', '上', '右上'], ['左', '中', '右'], ['左下', '下', '右下']]

# 每类任务的标准采集参数 (A, B)，与 print_task_card.SPEC 的模板对应
CARD_ARG = {
    'place_side': ('red_block_30mm', 'green_block_30mm'),
    'place_in': ('red_block_30mm', 'small_box'),
    'push_side': ('red_block_30mm', '-'),
    'stack': ('red_block_30mm', 'green_block_30mm'),
    'handover_static': ('red_block_30mm', '-'),
}


# 规划任务只展示在文档中，不为尚未接入 21 的任务生成命令。
HANDOVER_PLANS = {
    'give_to_hand': ('抓取物体递给人', 'Pick up the red block and give it to me.',
                     '抓起 → 送到交接位 → 停稳 → 人接稳并确认 → 松爪 → 手离开后撤回'),
    'take_from_hand_place': ('从人手取物放到指定位置', 'Take the red block from my hand and place it in the left tray.',
                             '静态接取 → 人松手并撤离 → 搬到指令指定的托盘 → 放稳松爪 → 撤回'),
}


def bucket(v, lo, hi):
    if v is None or not (lo <= v <= hi):
        return None
    return min(2, int((v - lo) / ((hi - lo) / 3)))


def pct(xs, p):
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(len(xs) * p))] if xs else None


def load_index():
    rows = list(csv.DictReader(IDX.open()))
    return [r for r in rows if r.get('success') == 'True']


def det_uv(ep_dir):
    """该集起点检测到的物体像素 (u, v)：来自 detections.jsonl（index.csv 只有 u 没有 v；
    start_w 是物体宽度像素，不是 v —— 这里别用错）。"""
    f = ep_dir / 'detections.jsonl'
    if not f.exists():
        return None
    for line in f.open():
        try:
            r = (json.loads(line).get('features') or {})
        except json.JSONDecodeError:
            continue
        if r.get('u') is not None and r.get('v') is not None:
            return float(r['u']), float(r['v'])
    return None


def load_ann(eid):
    p = ANN / f'{eid}.json'
    return json.loads(p.read_text()) if p.exists() else None


def release_id1(ep_dir, ann=None):
    """松爪时的 ID1。优先用标注里的 release 下标（可能是虚拟末状态，用 delta 还原）。"""
    f = ep_dir / 'steps.jsonl'
    if not f.exists():
        return None
    rows = [json.loads(l) for l in f.read_text().split('\n') if l.strip()]
    if not rows:
        return None
    idx = ((ann or {}).get('phases') or {}).get('release')
    if idx is not None:
        if idx < len(rows):
            return int(rows[idx]['axes']['1'])
        d = rows[-1].get('delta') or {}
        return int(rows[-1]['axes']['1']) + int(d.get('1', 0))
    return None


def collection_plan(side):
    """只为红搬绿左的正任务分配名额，不将反向测试或其他物体对算入。"""
    # 近、中、远的分界约为九格标定 x=204/251/311 mm 的中点，仅用于分层采样。
    bins = [0, 0, 0]
    in_band = measured = 0
    for ann in side:
        xy = ann.get('b_xy_mm')
        if xy:
            bins[0 if xy[0] < 230 else 1 if xy[0] < 280 else 2] += 1
        dy = (ann.get('label_check') or {}).get('dy_mm')
        dx = ann.get('aligned_dx_mm')
        if dy is not None and dx is not None:
            measured += 1
            in_band += 60 <= dy <= 80 and abs(dx) <= 60

    remaining = max(0, 35 - len(side))
    extra = [0, 0, 0]
    for _ in range(remaining):
        # 优先补最少的一档；并列时中、远优先，避免集中挑战近端极限。
        i = min((1, 2, 0), key=lambda j: bins[j] + extra[j])
        extra[i] += 1
    lines = [
        '### 正任务：红块放到绿块左边', '',
        f'**合格 {len(side)}/35 集，建议再采 {remaining} 集。** 35 是首轮试训目标，不是成功率保证。', '',
        '| 绿块 B 的位置（机器人底座坐标 x，mm） | 已合格 | 建议补采 |',
        '|---|---:|---:|',
    ]
    for name, n, add in zip(('近：x < 230', '中：230 ≤ x < 280', '远：x ≥ 280'), bins, extra):
        lines.append(f'| {name} | {n} | {add} |')
    if len(side) > sum(bins):
        lines.append(f'| B 坐标未知 | {len(side) - sum(bins)} | — |')
    lines += [
        '', '按 HOME 腕图估算 B 的远近，分档只用于补样。先补最少的一档；B 左右换位，留出左侧落点，红块从右上、右中、右下起步。只在可达范围内摆放。', '',
        f'目标：红块在绿块左侧 60–80 mm，前后差不超过 60 mm。按松爪位姿估算，{measured} 集可测，**{in_band} 集同时达标**。左侧关系通过不等于距离达标；仅作提示，不自动剔除。', '',
        '满 35 集先试训。用 10 个未用于训练的摆位测正任务，记录错抓、掉落、放偏。正任务稳定后，同一模型交换红绿角色再测 10 次，反向示范先不混入训练。', '',
        '### 计划新增：双向静态交接（尚无采集命令）', '',
        '| 任务 | 一集必须记录到哪里 |',
        '|---|---|',
        *(f'| {name} `{task}` | {steps} |' for task, (name, _, steps) in HANDOVER_PLANS.items()), '',
        '- 现有 `handover_static` 只表达从静止人手取物，未指定落点，也不是递给人。不要借用它记录这两种任务。',
        '- 正式采集前，先让采集、标注和导出保留交接方向、人工确认时刻、目标位置和对应指令。取物放置先用左右两个固定托盘，相同起点交替指定左、右，避免模型只记固定落点。',
        '- 先用支架和假手测试停稳、交接、撤回，不计入真人数据。当前无力反馈，不做动态交接；未验证限速、急停和防夹前，不做真人交接。',
        '- 条件具备后，每个方向先试采 5 集，逐集核对视频、阶段和导出指令。合格试采计入各自首轮 35 集，两个方向分开统计。', '',
    ]
    return lines


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--print', action='store_true')
    args = ap.parse_args()

    rows = load_index()
    place_ids = {p.stem for p in ANN.glob('*.json')}
    place_rows = [r for r in rows if r['id'] in place_ids]
    grasp_rows = [r for r in rows if r['id'] not in place_ids]

    L = []
    A = L.append
    A('# 数据分布（自动生成，勿手改）')
    A('')
    A('> 生成命令：`python3 tools/general_vla/src/data_stats.py`（或 `bash tools/general_vla/src/command/25_data_stats.sh`）')
    A('> 数据源：`diffusion_grasp/data/episodes/index.csv` + `general_vla/data/annotations/`；任务合格数按 `general_vla/data/task_annotation_report.csv` 的 `ok=True` 统计。')
    A('')
    A('## 0 任务种类与采集命令')
    A('')
    A('| 任务 | 示例指令 | 采集命令（从 `/home/dir/ws` 运行）或计划 | 合格集数 |')
    A('|---|---|---|---|')
    with (GV / 'data/task_annotation_report.csv').open() as report:
        ok_ids = {r['id'] for r in csv.DictReader(report) if r['ok'] == 'True'}
    accepted = [load_ann(r['id']) for r in place_rows if r['id'] in ok_ids]
    task_counts = collections.Counter(a['task'] for a in accepted)
    side = [a for a in accepted if a['task'] == 'place_side' and
            (a.get('object_name'), a.get('target_object')) == CARD_ARG['place_side']]
    for t in CARD.SPEC:
        a, b = CARD_ARG[t]
        instr = CARD.SPEC[t]['instr'].format(a=CARD.NOUN.get(a, a), b=CARD.NOUN.get(b, b))
        A(f'| {t} | {instr} | `bash tools/general_vla/src/command/21_collect_task.sh {t} {a} {b} 10` | {task_counts.get(t, 0)} |')
    for task, (name, instr, _) in HANDOVER_PLANS.items():
        A(f'| **{name}** `{task}` | {instr} | **计划中，暂无命令**。先试采 5 集，首轮共 35 集 | {task_counts[task]} |')
    A(f'| grasp（旧抓取集） | grasp the object on the table | — | {len(grasp_rows)} |')
    A('')
    A('按 `y` 记成功，失败按 `n`。每批结束运行终端打印的 `22_build_task_dataset.sh` 完整命令，再运行 `bash /home/dir/ws/tools/general_vla/src/command/25_data_stats.sh` 刷新本表。')
    A('')
    L.extend(collection_plan(side))
    A('## 1 总览')
    A('')
    A(f'| 项 | 值 |')
    A('|---|---|')
    A(f'| 训练集集数（success=True） | **{len(rows)}** |')
    A(f'| 其中 抓取集（grasp） | {len(grasp_rows)} |')
    A(f'| 其中 任务集（有标注 / 验收合格） | {len(place_rows)} / {len(accepted)} |')
    tot_tr = sum(int(r['n_transitions']) for r in rows if r['n_transitions'].isdigit())
    A(f'| 转移总数 | {tot_tr} |')
    A(f'| 物体种类 | {len({r["object"] for r in rows})} |')
    A(f'| 采集来源 | ' + '、'.join(f'{k} {v}' for k, v in collections.Counter(r['source'] for r in rows).most_common()) + ' |')
    dates = collections.Counter((r.get('collected_at') or '')[:8] for r in rows)
    A(f'| 采集日期（有最近 5 天） | ' + '、'.join(f'{d}({n})' for d, n in sorted(dates.items())[-5:]) + ' |')
    A('')

    # 物体分布
    A('## 2 物体分布')
    A('')
    A('| 物体 | 集数 | 任务集 |')
    A('|---|---|---|')
    cnt = collections.Counter(r['object'] for r in rows)
    cnt_place = collections.Counter(r['object'] for r in place_rows)
    for o, n in cnt.most_common():
        A(f'| {o} | {n} | {cnt_place.get(o, 0) or ""} |')
    A('')

    # 抓取段统计
    A('## 3 抓取段（全部集）')
    A('')
    nt = [int(r['n_transitions']) for r in rows if r['n_transitions'].isdigit()]
    A(f'- 转移步数：p50 **{st.median(nt):.0f}** / p90 **{pct(nt, 0.9)}** / max **{max(nt)}**')
    id1c = [int(r['id1_closed']) for r in rows if r['id1_closed'].isdigit()]
    if id1c:
        A(f'- 闭爪 ID1：p10 {pct(id1c,0.1)} / p50 **{st.median(id1c):.0f}** / p90 {pct(id1c,0.9)}')
    A('')

    # 起点九格覆盖（旧数据有 start_u/start_w；任务集没有）
    A('## 4 起点位置覆盖（九宫格，u/v 来自各集 detections.jsonl）')
    A('')
    grid_g = collections.Counter()
    have_uv = 0
    for r in grasp_rows:
        uv = det_uv(DG / 'data/episodes' / r['id'])
        if not uv:
            continue
        have_uv += 1
        i, j = bucket(uv[0], *CELL_U), bucket(uv[1], *CELL_V)
        if i is not None and j is not None:
            grid_g[CELL_NAMES[j][i]] += 1
    A(f'有 (u,v) 检测的集：{have_uv}/{len(grasp_rows)}；空 = 该格没有样本')
    A('')
    A('| v\\u 行 | 左 | 中 | 右 |')
    A('|---|---|---|---|')
    for j in range(3):
        A('| ' + ('上' if j == 0 else '中' if j == 1 else '下') + ' | ' +
          ' | '.join(str(grid_g.get(CELL_NAMES[j][i], 0)) for i in range(3)) + ' |')
    A('')

    # 搬运/放置段统计（任务集）
    A('## 5 搬运 / 放置段（任务集，来自标注）')
    A('')
    if not place_rows:
        A('（暂无任务集）')
    else:
        complete = 0
        dz, rel, dxy, steps = [], [], [], []
        for r in place_rows:
            ann = load_ann(r['id'])
            if not ann:
                continue
            ph = ann.get('phases') or {}
            tr = ann.get('transfer_mm')
            if tr:
                dxy.append((tr[0], tr[1]))
            if ann.get('target_z_mm') is not None:
                dz.append(ann['target_z_mm'])
            rid = release_id1(DG / 'data/episodes' / r['id'], ann)
            if rid:
                rel.append(rid)
            if 'close' in ph and 'release' in ph:
                steps.append(ph['release'] - ph['close'])
            if all(ph.get(k) is not None for k in ('close', 'lift', 'transport', 'release')):
                complete += 1
        A('| 指标 | 值 |')
        A('|---|---|')
        A(f'| 任务集数 | {len(place_rows)} |')
        A(f'| 四阶段齐全（close/lift/transport/release） | {complete} |')
        A(f'| 搬运 Δy（机器人左为正） mm | ' + (', '.join(f'{v[1]:+.0f}' for v in dxy) if dxy else '—') + ' |')
        A(f'| 搬运 Δx mm | ' + (', '.join(f'{v[0]:+.0f}' for v in dxy) if dxy else '—') + ' |')
        A(f'| 松爪高度 z mm | ' + (', '.join(f'{v:.0f}' for v in dz) if dz else '—') + ' |')
        A(f'| 松爪 ID1 | ' + (', '.join(str(v) for v in rel) if rel else '—') + ' |')
        A(f'| 闭爪→松爪 步数 | ' + (', '.join(str(v) for v in steps) if steps else '—') + ' |')
        A('')

    # 关系校验
    A('## 6 关系标签校验（place_side）')
    A('')
    chk = {}
    for r in place_rows:
        ann = load_ann(r['id']) or {}
        if ann.get('task') != 'place_side':
            continue
        c = ann.get('label_check') or {}
        k = {True: '通过', False: '相反/不明确', None: '未校验'}[c.get('ok')]
        chk[k] = chk.get(k, 0) + 1
    if chk:
        A('| 结果 | 集数 |')
        A('|---|---|')
        for k, n in chk.items():
            A(f'| {k} | {n} |')
    else:
        A('（暂无）')
    A('')

    # 深度覆盖
    A('## 7 深度覆盖')
    A('')
    n_depth = 0
    for r in rows:
        d = DG / 'data/episodes' / r['id'] / 'frames'
        if d.is_dir() and any(p.name.endswith('_depth_rgb.png') for p in d.iterdir()):
            n_depth += 1
    A(f'- 有深度编码图的集：**{n_depth}/{len(rows)}**')
    A('')

    md = '\n'.join(L) + '\n'
    if args.print:
        print(md)
    else:
        OUT.parent.mkdir(parents=True, exist_ok=True)
        OUT.write_text(md)
        print(f'wrote {OUT}  ({len(rows)} 集, {tot_tr} 转移)')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
