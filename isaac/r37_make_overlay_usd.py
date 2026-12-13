#!/usr/bin/env python3
"""云侧 R5 v2：overlay USD——把每个碰撞 prim 的几何复制为纯视觉副本（无 CollisionAPI），
品红材质。原碰撞 prim 保留物理不变（渲染器隐藏带 CollisionAPI 的 prim，故必须复制）。"""
import os
from pxr import Usd, UsdShade, UsdGeom, UsdPhysics, Sdf, Gf
from PIL import Image

BASE = "/root/autodl-tmp/isaac_smoke/assets"
import sys
SRC = sys.argv[1] if len(sys.argv) > 1 else f"{BASE}/armpi_ultra_tex.usdc"
DST = sys.argv[2] if len(sys.argv) > 2 else f"{BASE}/armpi_ultra_overlay.usdc"
TEXDIR = f"{BASE}/textures"
os.makedirs(TEXDIR, exist_ok=True)
png = os.path.join(TEXDIR, "collider_magenta.png")
Image.new("RGB", (4, 4), (255, 0, 255)).save(png)

s = Usd.Stage.Open(SRC)
mat = UsdShade.Material.Define(s, "/World/Looks/ColliderMagenta")
sh = UsdShade.Shader.Define(s, mat.GetPath().AppendChild("Shader"))
sh.CreateIdAttr("UsdPreviewSurface")
tex = UsdShade.Shader.Define(s, mat.GetPath().AppendChild("Tex"))
tex.CreateIdAttr("UsdUVTexture")
tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(png)
tex.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
st = UsdShade.Shader.Define(s, mat.GetPath().AppendChild("ST"))
st.CreateIdAttr("UsdPrimvarReader_float2")
st.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st.CreateOutput("result", Sdf.ValueTypeNames.Float2))
sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.CreateOutput("rgb", Sdf.ValueTypeNames.Float3))
mat.CreateSurfaceOutput().ConnectToSource(sh.CreateOutput("surface", Sdf.ValueTypeNames.Token))

n = 0
for p in list(s.Traverse()):
    if not p.HasAPI(UsdPhysics.CollisionAPI):
        continue
    parent = p.GetParent()
    new = s.DefinePrim(parent.GetPath().AppendChild("colvis_" + p.GetName()), p.GetTypeName())
    # 复制几何属性（不带任何 physics API）
    for attr in p.GetAttributes():
        name = attr.GetName()
        if name.startswith("physics:") or name.startswith("primvars:physics"):
            continue
        if attr.HasAuthoredValue():
            new.CreateAttribute(name, attr.GetTypeName()).Set(attr.Get())
    # 复制 local transform
    xf = UsdGeom.Xformable(p)
    ops = xf.GetOrderedXformOps()
    if ops:
        nxf = UsdGeom.Xformable(new)
        for op in ops:
            nxf.AddXformOp(op.GetOpType(), op.GetPrecision(), op.GetOpName()).Set(op.Get())
    UsdShade.MaterialBindingAPI.Apply(new).Bind(mat)
    UsdGeom.Imageable(new).CreatePurposeAttr().Set(UsdGeom.Tokens.default_)
    n += 1
s.Export(DST)
print(f"OVERLAY_V2 colvis_copies={n} -> {DST}")
