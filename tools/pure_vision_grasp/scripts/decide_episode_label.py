#!/usr/bin/env python3
"""Write the success label for one episode from two independent signals.

Signal A — pose (final wrist image, offline)
    ``grasp_pose_check`` compares the block's top edge with the two fingertip
    tops.  Straddled block => the block continues well above the fingers.
    Validated on 5 episodes: hits scored -42 / -20 / -16, misses -1 / +3.

Signal B — closing stall (final ID1 pulse)
    With the close target at 530 the jaws stop at 506 when they close on the
    block and at 513 when they close on air.  That is a 7-pulse margin only, so
    it is used as a second opinion, never alone.

Rule
----
    POSE_OK    and closed  -> success = true
    POSE_MISS  and not closed -> success = false
    anything else            -> success = null  (needs a human look)

Why not the old lift/Δv test: the block is clipped by the bottom border at the
grasp pose, so its centroid, ``v``, and apparent width are all distorted.  The
top edge is the only measurement clipping cannot fake, and ID1 is the servo's
own report.

Usage
-----
    python3 scripts/decide_episode_label.py --episode-dir <dir> [--episode 7]
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import grasp_pose_check  # noqa: E402

ID1_HIT_MAX = 510        # 506 = closed on the block, 513 = closed on air
ID1_CLOSED_MIN = 450     # below this the gripper never got near closed (235151: 313)


def load_rows(episode_dir):
    path = Path(episode_dir) / 'steps.jsonl'
    if not path.exists():
        return []
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def last_close(rows):
    """Gripper: (target, final pulse). Falls back to the last snapshot's ID1."""
    target = final = None
    for row in rows:
        if row.get('kind') == 'action' and row.get('action') and '1' in row['action']:
            target = row['action']['1']
            after = row.get('after') or {}
            if after.get('1') is not None:
                final = int(after['1'])
    if final is None:
        for row in reversed(rows):
            if row.get('kind') == 'snapshot' and row.get('axes'):
                final = int(row['axes'].get('1'))
                break
    return target, final


def decide(pose, id1_stall, id1_hit_max=ID1_HIT_MAX, id1_closed_min=ID1_CLOSED_MIN):
    pose_ok = pose.get('verdict') == 'POSE_OK'
    pose_miss = pose.get('verdict') == 'POSE_MISS'
    if id1_stall is None:
        return {'success': None, 'reason': 'no_gripper_reading',
                'pose_ok': pose_ok, 'closed': None}
    if id1_stall < id1_closed_min:
        # 例如 235151：姿态看着像夹住，但夹爪压根没合上（ID1=313）
        return {'success': False, 'reason': 'gripper_did_not_close',
                'pose_ok': pose_ok, 'closed': False}
    closed = id1_stall < id1_hit_max

    if closed is None:
        return {'success': None, 'reason': 'no_gripper_reading',
                'pose_ok': pose_ok, 'closed': None}
    if pose.get('verdict') == 'UNCERTAIN':
        # 姿态判不了（阴影污染 / 阈值带内）时用闭合值兜底：
        # 2026-10-29 实测 20 集，成功全部落在 505–507，失败全部 ≥513。
        if closed:
            return {'success': True, 'reason': 'closed_on_object_pose_uncertain',
                    'pose_ok': False, 'closed': True}
        return {'success': False, 'reason': 'closed_on_air_pose_uncertain',
                'pose_ok': False, 'closed': False}
    if pose_ok and closed:
        return {'success': True, 'reason': 'pose_ok_and_closed_on_object',
                'pose_ok': True, 'closed': True}
    if pose_miss and not closed:
        return {'success': False, 'reason': 'pose_miss_and_closed_on_air',
                'pose_ok': False, 'closed': False}
    if pose_ok and not closed:
        return {'success': None, 'reason': 'conflict_pose_ok_but_closed_on_air',
                'pose_ok': True, 'closed': False}
    return {'success': None, 'reason': 'conflict_pose_miss_but_closed_early',
            'pose_ok': False, 'closed': True}


def label_episode(episode_dir, episode='', id1_hit_max=ID1_HIT_MAX, background=''):
    rows = load_rows(episode_dir)
    image = grasp_pose_check.last_image(episode_dir)
    pose = (grasp_pose_check.evaluate(image) if image
            else {'verdict': 'UNCERTAIN', 'reason': 'no_image'})
    target, final = last_close(rows)
    verdict = decide(pose, final, id1_hit_max)
    previous = {}
    old_path = Path(episode_dir, 'label.json')
    if old_path.exists():
        try:
            previous = json.loads(old_path.read_text())
        except Exception:
            previous = {}
    record = {'episode': episode, 'ts': time.strftime('%Y-%m-%d %H:%M:%S'),
              'label_source': 'auto_pose_and_close',
              'background': background or previous.get('background'),
              'pose_verdict': pose.get('verdict'),
              'pose_reason': pose.get('reason'),
              'block_top': pose.get('block_top'),
              'left_finger_top': pose.get('left_finger_top'),
              'right_finger_top': pose.get('right_finger_top'),
              'block_minus_left': pose.get('block_minus_left'),
              'block_minus_right': pose.get('block_minus_right'),
              'close_target': target, 'id1_stall': final,
              'id1_hit_max': id1_hit_max, 'id1_closed_min': ID1_CLOSED_MIN,
              'image': None if image is None else Path(image).name,
              **verdict}
    Path(episode_dir, 'label.json').write_text(
        json.dumps(record, ensure_ascii=False, indent=1))
    return record


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--episode-dir', required=True)
    parser.add_argument('--episode', default='')
    parser.add_argument('--id1-hit-max', type=int, default=ID1_HIT_MAX)
    parser.add_argument('--background', default='',
                        help='本集桌面背景：plain / grid；留空沿用会话默认')
    args = parser.parse_args(argv)
    record = label_episode(args.episode_dir, args.episode, args.id1_hit_max,
                            args.background)
    print(json.dumps({k: record[k] for k in
                      ('episode', 'success', 'reason', 'pose_verdict',
                       'block_minus_left', 'block_minus_right', 'id1_stall')},
                     ensure_ascii=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
