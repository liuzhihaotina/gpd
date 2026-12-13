#!/usr/bin/env python3
"""生成 fix2 碰撞消融变体：--disable <substr...> 关闭匹配 prim 的 physics:collisionEnabled。

用法：
  python r40_make_variant.py in.usda out.usda palm        # 关 gripper_link_collision
  python r40_make_variant.py in.usda out.usda fingers     # 关 l_/r_ 指节+指尖
"""
import sys
from pxr import Usd, UsdPhysics, Sdf

src, dst, mode = sys.argv[1], sys.argv[2], sys.argv[3]
KEYS = {
    "palm": ("gripper_link_collision",),
    "fingers": ("l_in_link", "l_out_link", "r_in_link", "r_out_link", "l_link_1", "r_link_1", "_1"),
    "link5": ("link5_1",),
    "hand": ("l_", "r_", "gripper", "camera", "link5"),
}[mode]

s = Usd.Stage.Open(src)
n = 0
for p in s.Traverse():
    if not p.HasAPI(UsdPhysics.CollisionAPI):
        continue
    ps = str(p.GetPath())
    if not any(k in ps for k in KEYS):
        continue
    a = p.GetAttribute("physics:collisionEnabled")
    if not a:
        a = p.CreateAttribute("physics:collisionEnabled", Sdf.ValueTypeNames.Bool)
    a.Set(False)
    n += 1
s.Export(dst)
print(f"VARIANT {mode}: disabled {n} colliders -> {dst}")
