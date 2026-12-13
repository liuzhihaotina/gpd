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
