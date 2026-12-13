#!/usr/bin/env python3
"""阶段 0：ArmPi Ultra URDF 清洗（在 ROS 容器内运行，需先 source ROS + sim/install）。

用法：
  source /opt/ros/humble/setup.bash && source /home/dir/sim/install/setup.bash
  python3 /home/dir/sim/isaac/10_prepare_urdf.py

做五件事（对应方案文档 §6.2）：
  1. xacro 展开（$(find ...) 解析为绝对路径）
  2. 网格路径 file://绝对路径 → package://armpi_ultra_description/meshes/...
  3. base_link 碰撞体 1.0x1.0x0.025 大盒子 → 实测包围盒
  4. 重碰撞网格（>5000 三角面）→ 包围盒 box（视觉网格保留原 STL）
  5. 关节 effort/velocity 占位值 → 保守默认（待真机系统辨识），补 dynamics

不改：link/joint 拓扑、mimic 关系、视觉网格、坐标系。
输出：isaac/assets/urdf/armpi_ultra_clean.urdf + 同名 .report.json
"""
import json
import struct
import subprocess
import sys
import argparse
import xml.etree.ElementTree as ET
from pathlib import Path

SIM = Path(__file__).resolve().parent.parent
PKG = SIM / "src" / "armpi_ultra_description"
XACRO = PKG / "urdf" / "armpi_ultra.xacro"
OUT_DIR = SIM / "isaac" / "assets" / "urdf"
OUT = OUT_DIR / "armpi_ultra_clean.urdf"

HEAVY_TRI_LIMIT = 5000          # 碰撞网格三角面阈值
# 待真机辨识的保守默认（N·m / rad/s）；辨识后改这里
JOINT_DEFAULTS = {
    "joint1": (3.0, 4.0), "joint2": (3.0, 4.0), "joint3": (2.0, 4.0),
    "joint4": (1.5, 4.0), "joint5": (1.0, 4.0), "r_joint": (1.0, 4.0),
    "l_joint": (1.0, 4.0), "l_in_joint": (1.0, 4.0), "l_out_joint": (1.0, 4.0),
    "r_in_joint": (1.0, 4.0), "r_out_joint": (1.0, 4.0),
}
DYNAMICS = {"damping": "0.05", "friction": "0.02"}


def stl_stats(path: Path):
    """二进制 STL：三角面数 + 包围盒尺寸 (m)。"""
    with open(path, "rb") as f:
        head = f.read(84)
        if len(head) < 84:
            return None
        n = struct.unpack("<I", head[80:84])[0]
        mn = [1e9] * 3
        mx = [-1e9] * 3
        for _ in range(n):
            d = f.read(50)
            if len(d) < 50:
                break
            for k in range(3):
                v = struct.unpack("<3f", d[12 + k * 12:24 + k * 12])
                for i in range(3):
                    mn[i] = min(mn[i], v[i])
                    mx[i] = max(mx[i], v[i])
    return n, [round(mx[i] - mn[i], 4) for i in range(3)], [round((mx[i] + mn[i]) / 2, 4) for i in range(3)]


def mesh_path_of(geom):
    m = geom.find("mesh") if geom is not None else None
    return m.get("filename") if m is not None else None


def to_package_url(filename: str) -> str:
    # xacro 展开后可能是源码路径或 install/share 路径，统一锚定 /meshes/
    p = filename.replace("file://", "")
    idx = p.find("/meshes/")
    if idx < 0:
        raise ValueError(f"无法映射网格路径: {filename}")
    return "package://armpi_ultra_description" + p[idx:]


def package_to_local(url: str) -> Path:
    rel = url.split("package://armpi_ultra_description/", 1)[1]
    return PKG / rel


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--strip-mimic", action="store_true",
                    help="训练版简化：去掉 mimic 改独立驱动（默认保留 mimic）")
    args = ap.parse_args()
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    raw = subprocess.run(["xacro", str(XACRO)], capture_output=True, text=True, check=True).stdout
    root = ET.fromstring(raw)
    report = {"mesh_rewrites": 0, "collision_replacements": [], "joint_changes": [],
              "links": len(root.findall("link")), "joints": len(root.findall("joint"))}

    for link in root.findall("link"):
        name = link.get("name")
        # 零质量 body 会让 Newton/MJWarp 除零爆炸（2026-12-12 实测）：补小惯量
        if link.find("inertial") is None:
            inert = ET.SubElement(link, "inertial")
            ET.SubElement(inert, "origin", xyz="0 0 0", rpy="0 0 0")
            ET.SubElement(inert, "mass", value="0.001")
            ET.SubElement(inert, "inertia", ixx="1e-6", ixy="0", ixz="0",
                          iyy="1e-6", iyz="0", izz="1e-6")
            report.setdefault("inertial_added", []).append(name)
        for tag in ("visual", "collision"):
            for elem in link.findall(tag):
                geom = elem.find("geometry")
                fn = mesh_path_of(geom)
                if fn and fn.startswith("file://"):
                    url = to_package_url(fn)
                    geom.find("mesh").set("filename", url)
                    report["mesh_rewrites"] += 1
                    fn = url
                if tag == "collision" and fn and fn.startswith("package://"):
                    local = package_to_local(fn)
                    stats = stl_stats(local) if local.exists() else None
                    if stats and stats[0] > HEAVY_TRI_LIMIT:
                        n, bbox, center = stats
                        geom.remove(geom.find("mesh"))
                        box = ET.SubElement(geom, "box")
                        box.set("size", " ".join(str(b) for b in bbox))
                        orig = elem.find("origin")
                        if orig is None:
                            orig = ET.SubElement(elem, "origin")
                        orig.set("xyz", " ".join(str(c) for c in center))
                        orig.set("rpy", "0 0 0")
                        report["collision_replacements"].append(
                            {"link": name, "mesh": fn, "triangles": n, "box_size": bbox, "box_center": center})
        # base_link 的占位大盒子
        if name == "base_link":
            for col in link.findall("collision"):
                box = col.find("geometry/box")
                if box is not None and box.get("size", "").startswith("1.0 1.0"):
                    box.set("size", "0.29 0.18 0.08")
                    report["collision_replacements"].append(
                        {"link": name, "mesh": None, "triangles": 0,
                         "box_size": [0.29, 0.18, 0.08], "note": "占位大盒子→实测包围盒"})

    for joint in root.findall("joint"):
        jname = joint.get("name")
        # 训练版可选：去掉 mimic（部署时用软件耦合映射回真机）
        if args.strip_mimic:
            for mim in joint.findall("mimic"):
                joint.remove(mim)
                report.setdefault("mimic_removed", []).append(jname)
        if jname in JOINT_DEFAULTS:
            effort, vel = JOINT_DEFAULTS[jname]
            lim = joint.find("limit")
            if lim is not None:
                old = (lim.get("effort"), lim.get("velocity"))
                lim.set("effort", str(effort))
                lim.set("velocity", str(vel))
                report["joint_changes"].append({"joint": jname, "old": old, "new": (effort, vel)})
            if joint.find("dynamics") is None:
                ET.SubElement(joint, "dynamics", DYNAMICS)

    for tag in ("gazebo", "transmission"):
        for elem in root.findall(tag):
            root.remove(elem)

    ET.indent(root, space="  ")
    OUT.write_text('<?xml version="1.0" ?>\n' + ET.tostring(root, encoding="unicode"))
    # 复核
    check = ET.parse(OUT).getroot()
    assert len(check.findall("link")) == report["links"], "link 数变化"
    assert len(check.findall("joint")) == report["joints"], "joint 数变化"
    report["out"] = str(OUT)
    OUT.with_suffix(".report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2))
    print(json.dumps(report, ensure_ascii=False, indent=2))
    print(f"\nOK: {OUT}")


if __name__ == "__main__":
    sys.exit(main())
