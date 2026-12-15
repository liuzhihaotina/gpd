#!/usr/bin/env python3
"""data_stats.py — 统计数据集分布，生成可维护的《数据分布》文档。

用法:
    python3 src/data_stats.py            # 打印 + 写 docs/plan/40_多样任务采集/数据分布.md
    python3 src/data_stats.py --print    # 只打印

数据源（只读）:
    diffusion_grasp/data/episodes/index.csv       全部训练集索引
    diffusion_grasp/data/episodes/<id>/steps.jsonl 每步转移
    general_vla/data/annotations/<id>.json        阶段/目标位/关系校验（任务集）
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


def release_id1(ep_dir):
    """最后一步转移的松爪 ID1（末状态值，序列里看不到，要加 delta）"""
    f = ep_dir / 'steps.jsonl'
    if not f.exists():
        return None
    rows = [json.loads(l) for l in f.read_text().split('\n') if l.strip()]
    if not rows:
        return None
    d = rows[-1].get('delta') or {}
    return int(rows[-1]['axes']['1']) + int(d.get('1', 0)) if d.get('1') else None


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
    A('> 数据源：`diffusion_grasp/data/episodes/index.csv` + `general_vla/data/annotations/`')
    A('')
    A('## 0 任务种类与采集命令（每类自成体系）')
    A('')
    A('当前主采 **place_side**；其余四类已定义、未开跑。五类共用同一条链路：')
    A('`21 采集（含前置自检）` → `22 合并/标注/验收` → `25 重跑本统计`。')
    A('')
    A('| 任务 | 指令（数据集里存这句） | 已采合格集 |')
    A('|---|---|---|')
    task_counts = collections.Counter()
    for r in place_rows:
        ann = load_ann(r['id']) or {}
        if (ann.get('label_check') or {}).get('ok') is not False and 'reclose' not in (ann.get('phases') or {}):
            task_counts[ann.get('task') or '?'] += 1
    for t in CARD.SPEC:
        a, b = CARD_ARG[t]
        instr = CARD.SPEC[t]['instr'].format(a=CARD.NOUN.get(a, a), b=CARD.NOUN.get(b, b))
        A(f'| {t} | {instr} | {task_counts.get(t, 0)} |')
    A(f'| grasp（旧 857 抓取集） | grasp the object on the table | {len(grasp_rows)} |')
    A('')
    for t in CARD.SPEC:
        a, b = CARD_ARG[t]
        d = CARD.SPEC[t]
        an, bn = CARD.NOUN.get(a, a), CARD.NOUN.get(b, b)
        A(f'### {t}（已采 {task_counts.get(t, 0)} 集）')
        A('')
        A('```bash')
        A(f'bash tools/general_vla/src/command/21_collect_task.sh {t} {a} {b} 10')
        A('```')
        A('')
        A(f'- 指令：`{d["instr"].format(a=an, b=bn)}`')
        A(f'- 摆场：{d["setup"].format(A=a, B=b, a=an, b=bn)}')
        A('- 按键：')
        for i, k in enumerate(d['keys'], 1):
            A(f'  {i}. {k}')
        A(f'- 成功判据：{d["ok"].format(a=an, b=bn)}')
        A('')
    A('采完整理（一条命令，时间戳由 21 打印）：')
    A('')
    A('```bash')
    A('bash tools/general_vla/src/command/22_build_task_dataset.sh \\')
    A('  tools/general_vla/data/task_batches/<task>_<时间戳>.json')
    A('bash tools/general_vla/src/command/25_data_stats.sh    # 重新生成本文档')
    A('```')
    A('')
    A('摆放要求（操作员）：**开跑时 A 在 B 右边，放完在 B 左边 60–80mm 且前后对齐**；'
      '失败按 `n`，不要挪物体凑成功率。')
    A('')
    A('## 1 总览')
    A('')
    A(f'| 项 | 值 |')
    A('|---|---|')
    A(f'| 训练集集数（success=True） | **{len(rows)}** |')
    A(f'| 其中 抓取集（grasp） | {len(grasp_rows)} |')
    A(f'| 其中 任务集（有标注，当前为 place_side） | {len(place_rows)} |')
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
        trans, dz, rel, dxy, steps = [], [], [], [], []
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
            rid = release_id1(DG / 'data/episodes' / r['id'])
            if rid:
                rel.append(rid)
            if 'close' in ph and 'release' in ph:
                steps.append(ph['release'] - ph['close'])
            if ph.get('transport'):
                trans.append(ph['transport'][1] - ph['transport'][0])
        A('| 指标 | 值 |')
        A('|---|---|')
        A(f'| 任务集数 | {len(place_rows)} |')
        A(f'| 阶段完整（close/lift/transport/release） | {sum(1 for r in place_rows if (load_ann(r["id"]) or {}).get("phases", {}).get("release") is not None)} |')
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
