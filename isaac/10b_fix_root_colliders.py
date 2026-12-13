#!/usr/bin/env python3
"""K2 修复：指根碰撞体内缩至不跨中线（开位 gripper 系留 2mm 余量）。

只裁"开位时碰撞网格跨中线"的连杆；指尖开位内界不跨中线 → 不动（保留抓握面）。
输出 armpi_ultra_fix.urdf + report。用法：python3 10b_fix_root_colliders.py
"""
import importlib.util
import json
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("s34", HERE / "34_solve_grasp_poses.py")
s34 = importlib.util.module_from_spec(spec)
spec.loader.exec_module(s34)

URDF = HERE.parent / "isaac/assets/urdf/armpi_ultra_clean.urdf"
OUT = HERE.parent / "isaac/assets/urdf/armpi_ultra_fix3.urdf"
MARGIN = 0.017  # 块半宽15mm+2mm：指根/指中体必须让出方块通道
CANDIDATES = ["l_link", "r_link", "l_in_link", "r_in_link", "l_out_link", "r_out_link"]


def load_verts(name):
    p = HERE.parent / "src/armpi_ultra_description/meshes" / f"{name}.STL"
    d = p.read_bytes()
    n = struct.unpack("<I", d[80:84])[0]
    tris = np.frombuffer(d[84:84 + n * 50], dtype=np.uint8).reshape(n, 50)
    return tris[:, 12:48].copy().view("<f4").reshape(-1, 3).astype(float)


def main():
    fk = s34.FK()
    T = fk.transforms(s34.HOME_RAD, 1.1)
    Tg = T["gripper_link"]
    Tgi = np.linalg.inv(Tg)
    lo = T["l_out_link"][:3, 3]
    ro = T["r_out_link"][:3, 3]
    u = (lo - ro)
    u /= np.linalg.norm(u)
    ug = Tgi[:3, :3] @ u  # open axis in gripper frame
    root = ET.parse(URDF).getroot()
    report = []
    for link in root.findall("link"):
        name = link.get("name")
        if name not in CANDIDATES:
            continue
        side = 1.0 if name.startswith("l") else -1.0
        v_local = load_verts(name)
        v_g = (Tgi @ T[name] @ np.c_[v_local, np.ones(len(v_local))].T).T[:, :3]
        s = v_g @ ug
        keep = s * side >= MARGIN
        if keep.all():
            report.append({"link": name, "action": "skip(not crossing)", "inner_min_mm": float(s.min() * 1000) if side > 0 else float(-s.max() * 1000)})
            continue
        v_keep_g = v_g[keep]
        v_keep_local = (np.linalg.inv(T[name]) @ Tg @ np.c_[v_keep_g, np.ones(len(v_keep_g))].T).T[:, :3]
        mn = v_keep_local.min(0)
        mx = v_keep_local.max(0)
        size = (mx - mn).round(4)
        center = ((mx + mn) / 2).round(4)
        for col in link.findall("collision"):
            geom = col.find("geometry")
            for m in geom.findall("mesh"):
                geom.remove(m)
            box = ET.SubElement(geom, "box")
            box.set("size", " ".join(str(x) for x in size))
            orig = col.find("origin")
            if orig is None:
                orig = ET.SubElement(col, "origin")
            orig.set("xyz", " ".join(str(x) for x in center))
            orig.set("rpy", "0 0 0")
        report.append({"link": name, "action": "clipped", "removed_frac": float(1 - keep.mean()),
                       "box_size": size.tolist(), "box_center": center.tolist()})
    ET.indent(root, space="  ")
    OUT.write_text('<?xml version="1.0" ?>\n' + ET.tostring(root, encoding="unicode"))
    (OUT.with_suffix(".report.json")).write_text(json.dumps(report, ensure_ascii=False, indent=2))
    print(json.dumps(report, ensure_ascii=False, indent=2))
    print("OK:", OUT)


if __name__ == "__main__":
    main()
