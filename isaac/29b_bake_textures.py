#!/usr/bin/env python3
"""云侧：把平面色烘成 4x4 PNG 纹理并接到 diffuseColor（Warp 渲染器只认纹理路径）。

输出 armpi_ultra_tex.usdc + textures/ 目录。
"""
import os
from pxr import Usd, UsdShade, Sdf, Gf
from PIL import Image

SRC = "/root/autodl-tmp/isaac/armpi_ultra_color.usdc"
DST = "/root/autodl-tmp/isaac/armpi_ultra_tex.usdc"
TEXDIR = "/root/autodl-tmp/isaac/textures"
os.makedirs(TEXDIR, exist_ok=True)

s = Usd.Stage.Open(SRC)
n = 0
for p in s.Traverse():
    if not p.IsA(UsdShade.Shader):
        continue
    sh = UsdShade.Shader(p)
    if sh.GetShaderId() != "UsdPreviewSurface":
        continue
    col_inp = sh.GetInput("diffuseColor")
    if not col_inp or col_inp.Get() is None:
        continue
    col = col_inp.Get()
    name = p.GetName() + "_" + str(n)
    png = os.path.join(TEXDIR, name + ".png")
    rgb = tuple(int(round(c * 255)) for c in col)
    Image.new("RGB", (4, 4), rgb).save(png)
    # 纹理 shader
    tex = UsdShade.Shader.Define(s, p.GetPath().AppendChild("diffuseTex"))
    tex.CreateIdAttr("UsdUVTexture")
    tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(png)
    tex.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
    tex_out = tex.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
    # primvar reader for st
    st = UsdShade.Shader.Define(s, p.GetPath().AppendChild("stReader"))
    st.CreateIdAttr("UsdPrimvarReader_float2")
    st.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
    tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st.CreateOutput("result", Sdf.ValueTypeNames.Float2))
    col_inp.ConnectToSource(tex_out)
    n += 1
s.Export(DST)
print("TEX_BAKED:", n, "->", DST)
