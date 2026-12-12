#!/usr/bin/env python3
"""云侧：给 flatten USD 的 visual 材质上色（仿实机配色），输出 armpi_ultra_color.usdc。"""
from pxr import Usd, UsdShade, Sdf

SRC = "/root/autodl-tmp/isaac/armpi_ultra_vis_ds.usdc"
DST = "/root/autodl-tmp/isaac/armpi_ultra_color.usdc"

COLORS = {
    "base_link": (0.15, 0.15, 0.17),      # 底座黑
    "link1": (0.10, 0.45, 0.85),          # 阳极蓝
    "link2": (0.10, 0.45, 0.85),
    "link3": (0.10, 0.45, 0.85),
    "link4": (0.10, 0.45, 0.85),
    "link5": (0.10, 0.45, 0.85),
    "gripper_link": (0.08, 0.08, 0.09),   # 夹爪黑
    "l_link": (0.08, 0.08, 0.09), "l_in_link": (0.08, 0.08, 0.09),
    "l_out_link": (0.08, 0.08, 0.09), "r_link": (0.08, 0.08, 0.09),
    "r_in_link": (0.08, 0.08, 0.09), "r_out_link": (0.08, 0.08, 0.09),
    "camera_connet_link": (0.25, 0.25, 0.28),
}

s = Usd.Stage.Open(SRC)
n = 0
for p in s.Traverse():
    if not p.IsA(UsdShade.Material):
        continue
    # 材质绑定到哪个 mesh：看 material:binding 关系反向找
    pass
# 直接按 mesh prim 名字找其绑定材质并改 shader 颜色
for p in s.Traverse():
    if p.GetTypeName() == "Mesh":
        name = p.GetName()
        col = COLORS.get(name)
        if col is None:
            continue
        rel = p.GetRelationship("material:binding")
        targets = rel.GetTargets()
        if not targets:
            continue
        mat = UsdShade.Material(s.GetPrimAtPath(targets[0]))
        shader = None
        for child in mat.GetPrim().GetChildren():
            if child.IsA(UsdShade.Shader):
                shader = UsdShade.Shader(child)
                break
        if not shader:
            continue
        inp = shader.GetInput("diffuseColor")
        if not inp:
            inp = shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f)
        inp.Set(col)
        n += 1
s.Export(DST)
print("COLORED:", n, "->", DST)
