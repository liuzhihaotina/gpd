#!/usr/bin/env python3
"""Build the training set from the pure_vision_grasp collection.

Sources (read only):
    /ws/tools/pure_vision_grasp/data/抓取红木块序列集合   scripted replays and DAgger, red block
    data/collect/<date>/{episodes,rejected}/              expert_any.py via collect_expert.py
                                                          (source_path prefixed with collect/)
Output:             data/episodes/<id>/ + data/episodes/index.csv + data/excluded.csv

Layout
------
Episodes are stored flat, one directory each, named <YYYYMMDD_HHMMSS>_<source>.
Only episodes that pass the training rule are written; everything else is listed
in data/excluded.csv with the reason. Position, start u/w, collection source,
background and close value are columns of index.csv, not directories, so the set
can be filtered by any of them without moving files.

Training rule: the episode sits in an ``episodes/`` bucket of the source tree
(not rejected/uncertain/legacy, not the 人工成功样本_不入训练 or 未完成 folders),
its label.json says success=True, and it is not listed in data/manual_exclude.csv.
That file records episodes the operator rejected after review, so a rebuild does
not bring them back; the source tree itself is never edited.

One transition per pair of consecutive snapshots:
    obs    = image and read-back pose at snapshot i
    action = read-back pose at snapshot i+1 minus pose at i, for ID2..ID6
    close  = ID1 rose by more than CLOSE_RISE between the two snapshots
Using read-back poses instead of the logged commands fixes three problems in the
old converter: several commands shared one image, ID1 was logged as an absolute
target in scripted runs but as a delta in DAgger runs, and retries inflated the
commanded sums. The homing move of a scripted run (``initial`` -> ``pose0``) is
dropped: it is reset, not grasping. When homing was skipped (``initial`` ->
``pose1``, 37 episodes) that first move is the reach and is kept.

Only the start of a transition needs an image; the end only needs a full
read-back pose. If the read-back after the close failed (ID1 missing), a
close-only transition with zero arm delta is added from the last pose, and the
close value comes from label.json ``id1_stall``.

Usage:
    python3 scripts/build_dataset.py            # rebuild data/episodes from scratch
    python3 scripts/build_dataset.py --check    # report only, write nothing
"""
from __future__ import annotations

import argparse
import csv
import json
import shutil
import time
import sys
from pathlib import Path

SOURCE = Path('/ws/tools/pure_vision_grasp/data/抓取红木块序列集合')
ROOT = Path(__file__).resolve().parent.parent
try:                                     # 每物体实测的空夹闭爪值（只有笔填了）
    PROFILES = json.loads((ROOT / 'data' / 'object_profiles.json').read_text())
except Exception:                        # noqa: BLE001
    PROFILES = {}
SOURCES = (('', SOURCE), ('collect/', ROOT / 'data/collect'))   # (source_path prefix, root)
OUT = ROOT / 'data/episodes'
EXCLUDED = ROOT / 'data/excluded.csv'
MANUAL_EXCLUDE = ROOT / 'data/manual_exclude.csv'
ARM = ('1', '2', '3', '4', '5', '6')
CLOSE_RISE = 100          # ID1 pulses; old data: a close moves ID1 ~200. New manual: varies.
FEATURES = ('u', 'v', 'y_top', 'w', 's', 'du', 'dv')

INDEX_FIELDS = ['id', 'source', 'object', 'background', 'lighting', 'start_u', 'start_w', 'start_id2',
                'n_transitions', 'net_id1', 'net_id2', 'net_id3', 'net_id4', 'net_id5', 'net_id6',
                'id1_closed', 'grip', 'label_source', 'label_pending', 'success', 'policy_model',
                'sequence_file', 'collected_at', 'source_path']


def grip_kind(id1, empty_id1=None):
    """Grip verdict ONLY where a measured empty-clamp value exists.

    The old version used fixed bands (503-508 flat, >=510 empty) taken from the 2026-10-31
    gripper calibration. After the gripper/base changes those bands are simply wrong: the
    2026-11-27 episodes close on a 30 mm block at 500-520 and 344 of 622 episodes were
    labelled 'empty' although the operator watched every one of them being lifted.

    Rule now: if the object carries a measured `empty_id1` (data/object_profiles.json, only
    pen_10mm so far), compare against it; otherwise write 'n/a' instead of guessing.
    """
    if id1 is None:
        return 'unknown'
    if empty_id1 is None:
        return 'n/a'
    return 'empty' if id1 >= int(empty_id1) else 'held'


def read_json(path):
    return json.loads(path.read_text()) if path.exists() else {}


def load_manual_exclude():
    if not MANUAL_EXCLUDE.exists():
        return {}
    with MANUAL_EXCLUDE.open() as f:
        return {r['source_path']: r['reason'] for r in csv.DictReader(f)}


def exclusion_reason(rel, ep_dir, label, manual, keep_failed=False):
    if rel in manual:
        return f'manual:{manual[rel]}'
    allowed = ('episodes', 'rejected') if keep_failed else ('episodes',)
    if ep_dir.parent.name not in allowed:
        return f'bucket:{ep_dir.parent.name}'
    if label.get('success') is not True:
        if not label:
            return 'no_label'
        if not keep_failed:
            return 'label_not_success'
        return None          # kept on purpose: real data, even if the grasp failed
    return None


def build_episode(ep_dir, rel):
    meta = read_json(ep_dir / 'meta.json')
    label = read_json(ep_dir / 'label.json')
    rows = [json.loads(line) for line in (ep_dir / 'steps.jsonl').read_text().split('\n') if line.strip()]
    def full(axes):
        return axes and all(isinstance(axes.get(k), int) for k in ('1',) + ARM)

    def has_image(s):
        return bool(s.get('image')) and (ep_dir / s['image']).exists()

    snaps = [r for r in rows if r.get('kind') == 'snapshot' and full(r.get('axes'))]
    if len(snaps) >= 2 and snaps[0].get('tag') == 'initial' and snaps[1].get('tag') == 'pose0':
        snaps = snaps[1:]

    transitions = []
    next_id1 = []          # ID1 read back after each transition (close value of a close)

    def add(a, b_axes, close, next_tag, id1_after=None):
        i = len(transitions)
        next_id1.append(int(b_axes['1']) if id1_after is None else id1_after)
        transitions.append({
            'i': i,
            'frame': f'{i:03d}{Path(a["image"]).suffix or ".png"}',   # expert episodes are JPEG
            'source_image': a['image'],
            'frame_ext': (f'{i:03d}_ext.jpg' if a.get('image_ext') else None),
            'source_image_ext': a.get('image_ext'),
            'axes': {k: int(v) for k, v in a['axes'].items()},
            'features': {k: a.get(k) for k in FEATURES},
            'delta': {k: int(b_axes[k]) - int(a['axes'][k]) for k in ARM},
            'close': close,
            'next_tag': next_tag,
        })

    for a, b in zip(snaps, snaps[1:]):
        # placing (carry, descend, release, rise) is done by place.py and stored as one
        # 'placed' snapshot: lift -> placed would be one huge delta, so stop before it
        # 'placed' and 'final' are bookkeeping snapshots taken *after* the episode: the arm
        # travels back to HOME, so the delta is +300..+400 pulses. Training on them taught
        # "after closing, jump to HOME" (37 transitions, 35 with >80 pulses, max 397).
        if b.get('tag') in ('placed', 'final'):
            break
        if has_image(a):
            add(a, b['axes'], int(b['axes']['1']) - int(a['axes']['1']) > CLOSE_RISE, b.get('tag'))

    # expert episodes (collect_expert.py) have a lift after the close, so the close is
    # not necessarily the last transition
    closed = any(t['close'] for t in transitions)
    # Gradual closes (manual little-orange runs: 288→386→430→470→497) never raise ID1 by
    # CLOSE_RISE in a single step, so no transition was flagged and grip became 'unknown'
    # for 25 of 36 episodes. Fall back to the cumulative rise and the operator's id1_closed.
    if not closed and transitions and label.get('success') is True:
        cum, fallback = 0, None
        for i, t in enumerate(transitions):
            cum += t['delta']['1']
            if cum >= CLOSE_RISE:
                fallback = i
                break
        if fallback is None and isinstance(label.get('id1_closed'), int) \
                and label['id1_closed'] > 450:
            fallback = len(transitions) - 1
        if fallback is not None:
            transitions[fallback]['close'] = True
            if isinstance(label.get('id1_closed'), int):
                next_id1[fallback] = label['id1_closed']
            closed = True
    last_action = next((r.get('action') for r in reversed(rows) if r.get('kind') == 'action'), None) or {}
    stall = label.get('id1_stall')
    if not closed and '1' in last_action and isinstance(stall, int) and stall >= 450 \
            and snaps and has_image(snaps[-1]):
        add(snaps[-1], snaps[-1]['axes'], True, 'close_readback_missing', stall)
        closed = True
    if not transitions:
        return None, 'no_transition_with_image'

    source = meta.get('kind') or ('scripted' if meta.get('sequence_file') not in (None, 'None') else 'unknown')
    stamp = '_'.join(ep_dir.name.split('_')[-2:])
    first, last = snaps[0], snaps[-1]
    net = {k: int(last['axes'][k]) - int(first['axes'][k]) for k in ARM}
    id1_closed = next(n for t, n in zip(transitions, next_id1) if t['close']) if closed else None
    # 手动采集的 c 是 50 pulse 一步逐渐收紧（220→336→478→518），第一个跨越 CLOSE_RISE
    # 的那一步（336）只是"开始夹"，真正夹住是后续读到的值。label.json 里的 id1_closed
    # 是操作员看到夹住时的读回值，以它为准（2026-12-13 实测 index 记 336、实际 518）。
    if (label.get('label_source') or '').startswith('manual') \
            and isinstance(label.get('id1_closed'), int) and label['id1_closed'] > 450 \
            and (id1_closed is None or label['id1_closed'] > id1_closed):
        id1_closed = label['id1_closed']
    lab_src = label.get('label_source') or ''
    obj = meta.get('object') or 'red_block_30mm'
    row = {
        'id': f'{stamp}_{source}',
        'source': source,
        'object': obj,
        'background': label.get('background') or meta.get('background') or '',
        'lighting': meta.get('lighting') or '',
        'start_u': None if first.get('u') is None else round(first['u'], 1),
        'start_w': first.get('w'),
        'start_id2': int(first['axes']['2']),
        'n_transitions': len(transitions),
        **{f'net_id{k}': net[k] for k in ARM},
        'id1_closed': id1_closed,
        'grip': grip_kind(id1_closed, (PROFILES.get(obj) or {}).get('empty_id1')),
        'label_source': lab_src,
        'success': label.get('success') is True,
        'label_pending': 'pending' in lab_src,
        'policy_model': meta.get('model') or '',
        'sequence_file': '' if meta.get('sequence_file') in (None, 'None') else
                         str(Path(meta['sequence_file']).relative_to(SOURCE)),
        'collected_at': stamp,
        'source_path': rel,
    }
    # final.png: last snapshot with an image, even if its read-back failed, so the
    # picture after the close is kept (2026-11-01: dropping it showed an open gripper)
    final = next(r for r in reversed(rows) if r.get('kind') == 'snapshot' and has_image(r))
    return {'row': row, 'transitions': transitions, 'meta': meta, 'label': label,
            'final': final, 'final_axes': last['axes']}, None


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--check', action='store_true')
    parser.add_argument('--max-step', type=int, default=0,
                        help='drop transitions whose largest joint delta exceeds this (pulses). '
                             '0 = keep all. 120 is a good choice: the scripted expert reach '
                             'moves (pose1/pose2, 98 transitions) are legitimately large, so 80 '
                             'would remove the approach phase of 59 expert episodes')
    parser.add_argument('--keep-failed', action='store_true',
                        help='also keep episodes whose label says the grasp failed. Off by default: '
                             'training data must be successful grasps only')
    args = parser.parse_args()

    manual = load_manual_exclude()
    found = [(prefix + str(p.parent.relative_to(root)), p.parent)
             for prefix, root in SOURCES if root.exists()
             for p in sorted(root.rglob('steps.jsonl')) if 'pending' not in p.parts]
    unknown = sorted(set(manual) - {rel for rel, _ in found})
    if unknown:
        sys.exit(f'{MANUAL_EXCLUDE.name} lists paths not in the source trees: {unknown}')

    kept, excluded = [], []
    for rel, ep_dir in found:
        label = read_json(ep_dir / 'label.json')
        reason = exclusion_reason(rel, ep_dir, label, manual, args.keep_failed)
        built = None
        if reason is None:
            built, reason = build_episode(ep_dir, rel)
        if reason:
            excluded.append({'source_path': rel, 'reason': reason})
        else:
            kept.append((ep_dir, built))

    if args.max_step > 0:
        from collections import Counter as _C
        dropped = _C()
        for _, b in kept:
            keep_t = []
            for t in b['transitions']:
                if max(abs(t['delta'][k]) for k in ('3', '4', '5')) > args.max_step:
                    dropped[t.get('next_tag')] += 1
                else:
                    keep_t.append(t)
            for i, t in enumerate(keep_t):          # renumber so frame names stay consistent
                t['i'] = i
            b['transitions'] = keep_t
            b['row']['n_transitions'] = len(keep_t)
        print(f'--max-step {args.max_step}: dropped {sum(dropped.values())} transitions '
              f'({dropped.most_common(6)})')

    ids = [b['row']['id'] for _, b in kept]
    if len(ids) != len(set(ids)):
        sys.exit('duplicate episode ids: ' + str(sorted({i for i in ids if ids.count(i) > 1})))

    print(f'kept {len(kept)}  excluded {len(excluded)}  transitions {sum(len(b["transitions"]) for _, b in kept)}')
    if args.check:
        return

    if OUT.exists():
        for _try in range(5):                       # once failed with "Directory not empty"
            shutil.rmtree(OUT, ignore_errors=True)
            if not OUT.exists():
                break
            time.sleep(0.5)
        if OUT.exists():
            raise SystemExit(f'清不掉 {OUT}（还有别的进程在写？）：{list(OUT.iterdir())[:3]}')
    OUT.mkdir(parents=True)
    for ep_dir, b in kept:
        dst = OUT / b['row']['id']
        (dst / 'frames').mkdir(parents=True)
        for t in b['transitions']:
            shutil.copy2(ep_dir / t['source_image'], dst / 'frames' / t['frame'])
            if t.get('source_image_ext'):
                src_ext = ep_dir / t['source_image_ext']
                if src_ext.exists():
                    shutil.copy2(src_ext, dst / 'frames' / t['frame_ext'])
            # 深度：采集时 --save-ext 会存 NNN_depth_rgb.png（喂模型）+ NNN_depth.npz（原始，
            # 便于换编码参数重算）。以前没复制，结果 data/episodes 里一集都没有深度，
            # to_lerobot 只能回退腕部图（2026-11-27 发现）
            src_stem, dst_stem = Path(t['source_image']).stem, Path(t['frame']).stem
            for suf in ('_depth_rgb.png', '_depth.npz'):
                src_d = ep_dir / 'frames' / f'{src_stem}{suf}'
                if src_d.exists():
                    shutil.copy2(src_d, dst / 'frames' / f'{dst_stem}{suf}')
        shutil.copy2(ep_dir / b['final']['image'], dst / 'frames' / ('final' + (Path(b['final']['image']).suffix or '.png')))
        # Keep the placement record: coverage_report and the close-pose fits read u/v from it,
        # and rebuilding used to wipe them (coverage for the red block fell 135 -> 48).
        det_src = ep_dir / 'detections.jsonl'
        if det_src.exists():
            shutil.copy2(det_src, dst / 'detections.jsonl')
        with (dst / 'steps.jsonl').open('w') as f:
            for t in b['transitions']:
                f.write(json.dumps(t, ensure_ascii=False) + '\n')
        (dst / 'meta.json').write_text(json.dumps(
            {'index': b['row'], 'source_meta': b['meta'], 'source_label': b['label'],
             'final_axes': b['final_axes']}, ensure_ascii=False, indent=1))

    with (OUT / 'index.csv').open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=INDEX_FIELDS)
        writer.writeheader()
        writer.writerows(b['row'] for _, b in kept)
    with EXCLUDED.open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=['source_path', 'reason'])
        writer.writeheader()
        writer.writerows(excluded)
    print(f'wrote {OUT} and {EXCLUDED}')


if __name__ == '__main__':
    main()
