#!/usr/bin/env python3
"""云侧（bjb2）：从分层训练 USD 一步重建渲染链：flatten+去instance → doubleSided → 配色 → 纹理烘焙。

输出 assets/armpi_ultra_tex.usdc + assets/textures/。供 r28/r31 渲染用。
"""
import os
from pxr import Usd, UsdShade, UsdGeom, Sdf
from PIL import Image

BASE = "/root/autodl-tmp/isaac_smoke/assets"
import sys
SRC = sys.argv[1] if len(sys.argv) > 1 else f"{BASE}/usd/armpi_ultra_clean/armpi_ultra_clean.usda"
VIS = sys.argv[2] if len(sys.argv) > 2 else f"{BASE}/armpi_ultra_vis.usdc"
TEX = sys.argv[3] if len(sys.argv) > 3 else f"{BASE}/armpi_ultra_tex.usdc"
TEXDIR = f"{BASE}/textures"
os.makedirs(TEXDIR, exist_ok=True)

COLORS = {
    "base_link": (0.15, 0.15, 0.17),
    "link1": (0.10, 0.45, 0.85), "link2": (0.10, 0.45, 0.85),
    "link3": (0.10, 0.45, 0.85), "link4": (0.10, 0.45, 0.85),
    "link5": (0.10, 0.45, 0.85),
    "gripper_link": (0.08, 0.08, 0.09),
    "l_link": (0.08, 0.08, 0.09), "l_in_link": (0.08, 0.08, 0.09),
    "l_out_link": (0.08, 0.08, 0.09), "r_link": (0.08, 0.08, 0.09),
    "r_in_link": (0.08, 0.08, 0.09), "r_out_link": (0.08, 0.08, 0.09),
    "camera_connet_link": (0.80, 0.82, 0.85),  # 实机银色金属（2026-12-13 对照真机帧修正）
}

s = Usd.Stage.Open(SRC)
for p in s.Traverse():
    if p.IsInstanceable():
        p.SetInstanceable(False)
flat = s.Flatten()
flat.Export(VIS)
s = Usd.Stage.Open(VIS)
ncol = ntex = 0
for p in s.Traverse():
    if p.GetTypeName() == "Mesh":
        col = COLORS.get(p.GetName())
        if col is None:
            continue
        rel = p.GetRelationship("material:binding")
        tg = rel.GetTargets()
        if not tg:
            continue
        mat = UsdShade.Material(s.GetPrimAtPath(tg[0]))
        shader = None
        for c in mat.GetPrim().GetChildren():
            if c.IsA(UsdShade.Shader):
                shader = UsdShade.Shader(c)
                break
        if not shader:
            continue
        inp = shader.GetInput("diffuseColor") or shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f)
        inp.Set(col)
        ds = shader.GetInput("doubleSided") or shader.CreateInput("doubleSided", Sdf.ValueTypeNames.Bool)
        ds.Set(True)
        ncol += 1
        png = os.path.join(TEXDIR, p.GetName() + ".png")
        Image.new("RGB", (4, 4), tuple(int(round(c * 255)) for c in col)).save(png)
        tex = UsdShade.Shader.Define(s, shader.GetPath().AppendChild("diffuseTex"))
        tex.CreateIdAttr("UsdUVTexture")
        tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(png)
        tex.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
        st = UsdShade.Shader.Define(s, shader.GetPath().AppendChild("stReader"))
        st.CreateIdAttr("UsdPrimvarReader_float2")
        st.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
        tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(
            st.CreateOutput("result", Sdf.ValueTypeNames.Float2))
        inp.ConnectToSource(tex.CreateOutput("rgb", Sdf.ValueTypeNames.Float3))
        ntex += 1
s.Export(TEX)
print(f"CHAIN_DONE colored={ncol} tex={ntex} -> {TEX}")
