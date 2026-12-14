#!/usr/bin/env python3
"""grid_map.py — 九宫格 → 机器人 base 坐标（mm）。唯一稳定参考系是机器人 base。

数据来自 diffusion_grasp/data/calib_reach/law.json（像素→抓取点的二次拟合），
这里离线算好固定值并缓存，避免标注脚本依赖 opencv/ROS。

| 格 | x | y | 朝向 |
|----|---|---|------|
| 左上 | 306 | 113 | 139 |
| 上   | 311 |   8 | 143 |
| 右上 | 305 |-103 | 140 |
| 左   | 246 | 107 | 152 |
| 中   | 251 |   9 | 155 |
| 右   | 247 | -97 | 153 |
| 左下 | 197 | 102 | 162 |
| 下   | 204 |   9 | 166 |
| 右下 | 200 | -90 | 162 |
"""
from __future__ import annotations
import json
import pathlib
from pathlib import Path

LAW = Path('/home/dir/ws/tools/diffusion_grasp/data/calib_reach/law.json')

# 缓存值（2026-12-13 由 law.json 算出，law 变了要重算）
CELLS = {
    '左上': (306, 113, 139), '上': (311, 8, 143), '右上': (305, -103, 140),
    '左': (246, 107, 152), '中': (251, 9, 155), '右': (247, -97, 153),
    '左下': (197, 102, 162), '下': (204, 9, 166), '右下': (200, -90, 162),
}

# 任务要求的关系：place_side 要求 A 在 B 的机器人左（y 更大）
RELATION = {
    'place_side': ('left', 'A 松爪点应在 B 所在格的左侧（机器 y 更大）'),
}


def cell_xy(name: str | None):
    if not name:
        return None
    c = CELLS.get(name.strip())
    return None if c is None else (c[0], c[1])


def recompute() -> dict:
    """用 law.json 重算九格坐标并对比缓存（law 被重新拟合后调用）。"""
    import sys
    sys.path.insert(0, '/home/dir/ws/tools/diffusion_grasp/scripts')
    import place as PL
    law = json.loads(LAW.read_text())
    out = {}
    for name in PL.REGIONS:
        u, v = PL.region_uv(law, name)
        x, y, pitch = PL.target_point(law, u, v)
        out[name] = (round(x * 1000), round(y * 1000), round(pitch))
    return out


def check_relation(task: str, target_xy_mm, b_at: str | None, margin_mm: float = 30.0) -> dict:
    """判断一集是否满足任务要求的关系。

    返回 {ok: True|False|None, reason, dy_mm}
      True  = 关系成立
      False = 关系相反 / 几乎重叠（标签是假的，不能进训练）
      None  = 缺 b_at，无法校验（不判死，但要报出来）
    """
    spec = RELATION.get(task)
    if not spec:
        return {'ok': None, 'reason': '该任务不做关系校验', 'dy_mm': None}
    want, desc = spec
    bxy = cell_xy(b_at)
    if bxy is None:
        return {'ok': None, 'reason': f'缺 b_at（B 摆在哪格），无法校验：{desc}', 'dy_mm': None}
    if not target_xy_mm:
        return {'ok': None, 'reason': '没有 target_xy_mm（松爪位姿没算出来）', 'dy_mm': None}
    dy = float(target_xy_mm[1]) - float(bxy[1])
    if abs(dy) < margin_mm:
        return {'ok': False, 'reason': f'A 几乎压在 B 上（Δy={dy:+.0f} mm < 容差 {margin_mm:.0f}），关系不明确',
                'dy_mm': round(dy, 1)}
    got = 'left' if dy > 0 else 'right'
    if got == want:
        return {'ok': True, 'reason': f'A 在 B 左侧 Δy={dy:+.0f} mm', 'dy_mm': round(dy, 1)}
    return {'ok': False, 'reason': f'要求 {want}，实测 A 在 B {got}（Δy={dy:+.0f} mm）——标签与动作相反',
            'dy_mm': round(dy, 1)}


def check_relation_xy(task: str, target_xy_mm, b_xy_mm, margin_mm: float = 30.0) -> dict:
    """同 check_relation，但 B 的位置直接以机器人坐标给出（自动测得）。"""
    spec = RELATION.get(task)
    if not spec:
        return {'ok': None, 'reason': '该任务不做关系校验', 'dy_mm': None}
    want, desc = spec
    if not target_xy_mm or not b_xy_mm:
        return {'ok': None, 'reason': '缺 A 或 B 的坐标', 'dy_mm': None}
    dy = float(target_xy_mm[1]) - float(b_xy_mm[1])
    if abs(dy) < margin_mm:
        return {'ok': False, 'reason': f'A 几乎压在 B 上（Δy={dy:+.0f} mm < {margin_mm:.0f}）',
                'dy_mm': round(dy, 1)}
    got = 'left' if dy > 0 else 'right'
    if got == want:
        return {'ok': True, 'reason': f'A 在 B 左侧 Δy={dy:+.0f} mm', 'dy_mm': round(dy, 1)}
    return {'ok': False, 'reason': f'要求 {want}，实测 A 在 B {got}（Δy={dy:+.0f} mm）——标签与动作相反',
            'dy_mm': round(dy, 1)}


if __name__ == '__main__':
    import sys
    print('cells:'); [print(f'  {k:3s} x={v[0]:4d} y={v[1]:5d} pitch={v[2]}') for k, v in CELLS.items()]
    if '--recompute' in sys.argv:
        new = recompute()
        print('recomputed:', new)
        diff = {k: (CELLS[k], new[k]) for k in new if CELLS.get(k) != new[k]}
        print('与缓存不一致:', diff or '无')
    if len(sys.argv) > 1 and sys.argv[1].startswith('{'):   # 直接传入 json 参数试算
        pass


# ── B 的自动定位（不用操作员填格名）──────────────────────────────────────────
COLOUR_BY_NAME = {          # 物体名 → 检测颜色（object_profiles.json 优先，这里兜底）
    'green_block_30mm': 'green', 'red_block_30mm': 'red', 'blue_cuboid_30mm': 'blue',
    'red_cylinder_30mm': 'red', 'little_orange_45mm': 'orange', 'orange_55mm': 'orange',
    'yellow_eraser_20mm': 'yellow', 'yellow_screwdriver_13mm': 'yellow',
}
HSV = {'red': ((0, 70, 60), (10, 255, 255)), 'red2': ((170, 70, 60), (180, 255, 255)),
       'orange': ((8, 80, 80), (25, 255, 255)),
       'yellow': ((22, 80, 80), (38, 255, 255)), 'green': ((40, 60, 50), (95, 255, 255)),
       'blue': ((95, 70, 50), (130, 255, 255)), 'purple': ((130, 50, 50), (165, 255, 255))}


def locate_wrist(img_path, colour: str, min_px: int = 400):
    """腕图里找某颜色的最大块 → 质心 (u, v) 与其面积；用 law 换成机器人坐标。

    腕部相机刚性固定在臂上，HOME 视角下这张图与 law.json 的像素标定是同一套，
    所以不需要外部相机、也不需要外参。
    """
    import cv2
    import numpy as np
    from PIL import Image
    img = np.asarray(Image.open(img_path).convert('RGB'))
    hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV)
    lo, hi = HSV[colour]
    m = cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
    if colour == 'red':      # 红色在 HSV 里跨 0°，两段都要
        lo2, hi2 = HSV['red2']
        m = cv2.bitwise_or(m, cv2.inRange(hsv, np.array(lo2, np.uint8), np.array(hi2, np.uint8)))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    n, lab, stats, cent = cv2.connectedComponentsWithStats(m, 8)
    if n < 2:
        return None
    k = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    area = int(stats[k, cv2.CC_STAT_AREA])
    if area < min_px:
        return None
    u, v = float(cent[k][0]), float(cent[k][1])
    law = json.loads(LAW.read_text())
    import sys
    sys.path.insert(0, '/home/dir/ws/tools/diffusion_grasp/scripts')
    import place as PL
    x, y, _ = PL.target_point(law, u, v)
    return {'colour': colour, 'uv': [round(u, 1), round(v, 1)], 'px': area,
            'xy_mm': [round(x * 1000, 1), round(y * 1000, 1)]}


def auto_obj(ep_dir, name: str | None):
    """同上，但按物体名找（用 COLOUR_BY_NAME / object_profiles 的颜色）。"""
    return auto_b(ep_dir, name)


def auto_b(ep_dir, b_name: str | None):
    """从一集的 HOME 腕图自动测 B 的位置（机器人 base, mm）。找不到返回 None。"""
    from pathlib import Path
    ep = Path(ep_dir)
    steps_file = ep / 'steps.jsonl'
    if not steps_file.exists():
        return None
    steps = [json.loads(l) for l in steps_file.read_text().split('\n') if l.strip()]
    if not steps:
        return None
    colour = COLOUR_BY_NAME.get(b_name or '')
    if colour is None:
        prof = Path('/home/dir/ws/tools/diffusion_grasp/data/object_profiles.json')
        if prof.exists() and b_name:
            colour = (json.loads(prof.read_text()).get(b_name) or {}).get('color')
    if not colour:
        # 腕部相机只有 RGB（step server 未订阅腕部深度），没有颜色时无法可靠分割 →
        # 返回 None，让调用方退回 b_at 人工覆盖或探针触测。
        return None
    for s in steps:                      # 优先 HOME 那张，退而用第一张有图的
        rel = s.get('frame') or s.get('image')     # data/episodes 用 frame, collect 用 image
        if not rel:
            continue
        # data/episodes 里 frame 只存文件名，实体在 frames/ 下；collect 里是 frames/xxx.jpg
        cand = [ep / rel, ep / 'frames' / rel, ep / 'frames' / pathlib.Path(rel).name]
        p = next((c for c in cand if c.is_file()), None)
        if p is not None:
            r = locate_wrist(p, colour)
            if r:
                r['source'] = f'auto:{p.name}'
                return r
    return None
