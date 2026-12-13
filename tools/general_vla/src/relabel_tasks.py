#!/usr/bin/env python3
"""relabel_tasks.py — 把 LeRobot 数据集的任务字符串改成「每集自己的任务」（多样任务训练用）。

背景：diffusion_grasp/scripts/to_lerobot.py 只写一个全局 prompt（第一条 task）。
本脚本按 episode 的 annotation.json 改写 meta/tasks.jsonl、meta/episodes.jsonl、info.json
和每个 parquet 的 task_index 列。

episode_index → episode_id 用 (帧数, 首帧 state) 精确匹配，不依赖导出顺序。

用法（SLA venv）：
  python3 src/relabel_tasks.py --dataset /root/autodl-tmp/sla/data/ours_tasks \
      --episodes /home/dir/ws/tools/diffusion_grasp/data/episodes
"""
from __future__ import annotations
import argparse, collections, hashlib, json
from pathlib import Path

ORDER = ('2', '3', '4', '5', '6', '1')
GRASP_INSTR = ['grasp the object on the table']   # 旧抓取集默认任务串


def h(s: str) -> int:
    return int(hashlib.sha256(s.encode()).hexdigest()[:8], 16)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dataset', type=Path, required=True)
    ap.add_argument('--episodes', type=Path,
                    default=Path('/home/dir/ws/tools/diffusion_grasp/data/episodes'))
    ap.add_argument('--ann-dir', type=Path,
                    default=Path('/home/dir/ws/tools/general_vla/data/annotations'))
    ap.add_argument('--dry-run', action='store_true')
    args = ap.parse_args()

    import pyarrow as pa
    import pyarrow.parquet as pq

    eps_meta = [json.loads(l) for l in (args.dataset / 'meta/episodes.jsonl').open() if l.strip()]
    parquets = sorted((args.dataset / 'data').rglob('*.parquet'))
    assert len(parquets) == len(eps_meta), f'parquet {len(parquets)} != episodes.jsonl {len(eps_meta)}'

    # 建 (长度, 首帧 state) → eid 索引
    index: dict[tuple, list[str]] = collections.defaultdict(list)
    for d in args.episodes.iterdir():
        if not (d / 'steps.jsonl').exists():
            continue
        steps = [json.loads(l) for l in (d / 'steps.jsonl').open() if l.strip()]
        key = (len(steps), tuple(round(float(steps[0]['axes'][k]) / 1000, 3) for k in ORDER))
        index[key].append(d.name)

    ep_task: dict[int, str] = {}
    ep_eid: dict[int, str] = {}
    n_default = 0
    for p in parquets:
        tb = pq.read_table(p, columns=['observation.state'])
        full = tb.column('observation.state')[0].as_py()
        st = tuple(round(float(v), 3) for v in full[:6])   # 只比前 6 维：第 7 维是物体高度（to_lerobot --state-dim 7）
        cand = index.get((tb.num_rows, st), [])
        ei = int(p.stem.split('_')[1])
        if not cand:
            raise SystemExit(f'FATAL: 解不出 {p.name} 对应的 episode（长度/首帧 state 不匹配）')
        ann_file = args.ann_dir / f'{cand[0]}.json'
        if not ann_file.exists():
            ann_file = args.episodes / cand[0] / 'annotation.json'   # 兼容旧位置
        if ann_file.exists():
            ann = json.loads(ann_file.read_text())
            instrs = ann.get('instruction') or []
        else:
            # 旧 857 抓取集没有 annotation：归入 grasp 任务，保留原通用指令（与 ours20a 训练口径一致）
            instrs = GRASP_INSTR
            n_default += 1
        if not instrs:
            raise SystemExit(f'FATAL: {cand[0]} annotation 没有 instruction')
        ep_eid[ei] = cand[0]
        ep_task[ei] = instrs[h(cand[0]) % len(instrs)]

    tasks = sorted(set(ep_task.values()))
    tidx = {t: i for i, t in enumerate(tasks)}
    print(f'{len(ep_task)} 集 / {len(tasks)} 条唯一指令（无 annotation 走 grasp 默认串：{n_default} 集）')
    for t in tasks:
        print(f'  {tidx[t]:3d}  {t}')
    if args.dry_run:
        return

    (args.dataset / 'meta/tasks.jsonl').unlink(missing_ok=True)
    with (args.dataset / 'meta/tasks.jsonl').open('w') as f:
        for t, i in tidx.items():
            f.write(json.dumps({'task_index': i, 'task': t}, ensure_ascii=False) + '\n')

    (args.dataset / 'meta/episodes.jsonl').unlink()
    with (args.dataset / 'meta/episodes.jsonl').open('w') as f:
        for e in eps_meta:
            ei = e['episode_index']
            e = dict(e)
            e['tasks'] = [ep_task[ei]]
            e['episode_id'] = ep_eid[ei]
            f.write(json.dumps(e, ensure_ascii=False) + '\n')

    info = json.load((args.dataset / 'meta/info.json').open())
    info['total_tasks'] = len(tasks)
    (args.dataset / 'meta/info.json').unlink()
    json.dump(info, (args.dataset / 'meta/info.json').open('w'), indent=2, ensure_ascii=False)

    for p in parquets:
        ei = int(p.stem.split('_')[1])
        tb = pq.read_table(p)
        col = pa.array([tidx[ep_task[ei]]] * tb.num_rows, type=pa.int64())
        tb = tb.set_column(tb.schema.get_field_index('task_index'), 'task_index', col)
        tmp = p.with_suffix('.tmp')
        pq.write_table(tb, tmp)
        tmp.replace(p)

    # 抽验
    for p in parquets[:3] + parquets[-3:]:
        ei = int(p.stem.split('_')[1])
        got = pq.read_table(p, columns=['task_index']).column('task_index')[0].as_py()
        assert got == tidx[ep_task[ei]], f'verify fail {p.name}'
    print('relabel done + spot-verified')


if __name__ == '__main__':
    main()
