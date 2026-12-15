#!/usr/bin/env python3
"""本地 FK 求解抓取位形（不依赖 sim）：输出 above/down/lift 三组关节目标 JSON。

tip = l_out_link 与 r_out_link 原点中点；夹爪开度固定开/闭两种。
用法：python3 34_solve_grasp_poses.py --x 0.15 --y 0.0
"""
import argparse
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

_CAND = [Path(__file__).resolve().parent / "armpi_ultra_clean.urdf",
         Path(__file__).resolve().parent / "assets/urdf/armpi_ultra_clean.urdf",
         Path(__file__).resolve().parent.parent / "isaac/assets/urdf/armpi_ultra_clean.urdf"]
URDF = next(c for c in _CAND if c.exists())
ARM = ["joint1", "joint2", "joint3", "joint4", "joint5"]
HOME_RAD = [0.0, -0.3938, 1.3826, 1.6382, 0.0]  # 真机 HOME pulse 换算
SIGNS = {"r_joint": 1, "l_joint": -1, "l_in_joint": -1, "l_out_joint": 1, "r_in_joint": -1, "r_out_joint": 1}


def rpy_matrix(rpy):
    r, p, y = rpy
    cr, sr = np.cos(r), np.sin(r)
    cp, sp = np.cos(p), np.sin(p)
    cy, sy = np.cos(y), np.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def axis_angle(axis, q):
    a = np.array(axis, float)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(q) * K + (1 - np.cos(q)) * (K @ K)


class FK:
    def __init__(self):
        root = ET.parse(URDF).getroot()
        self.joints = {}
        for j in root.findall("joint"):
            o = j.find("origin")
            xyz = [float(v) for v in (o.get("xyz", "0 0 0").split())] if o is not None else [0, 0, 0]
            rpy = [float(v) for v in (o.get("rpy", "0 0 0").split())] if o is not None else [0, 0, 0]
            ax = j.find("axis")
            axis = [float(v) for v in ax.get("xyz", "1 0 0").split()] if ax is not None else [1, 0, 0]
            self.joints[j.get("name")] = dict(
                parent=j.find("parent").get("link"), child=j.find("child").get("link"),
                xyz=xyz, rpy=rpy, axis=axis, type=j.get("type"))
        self.links = [l.get("name") for l in root.findall("link")]

    def transforms(self, q_arm, grip):
        q = dict(zip(ARM, q_arm))
        q.update({k: grip * v for k, v in SIGNS.items()})
        T = {self.joints["joint1"]["parent"]: np.eye(4)}
        for name, j in self.joints.items():
            O = np.eye(4)
            O[:3, :3] = rpy_matrix(j["rpy"])
            O[:3, 3] = j["xyz"]
            R = np.eye(4)
            if j["type"] == "revolute":
                R[:3, :3] = axis_angle(j["axis"], q.get(name, 0.0))
            T[j["child"]] = T[j["parent"]] @ O @ R
        return T

    def tip(self, q_arm, grip):
        q = dict(zip(ARM, q_arm))
        q.update({k: grip * v for k, v in SIGNS.items()})
        T = {self.joints["joint1"]["parent"]: np.eye(4)}
        # 拓扑序：按 URDF joint 顺序即可（链式）
        for name, j in self.joints.items():
            Tp = T[j["parent"]]
            O = np.eye(4)
            O[:3, :3] = rpy_matrix(j["rpy"])
            O[:3, 3] = j["xyz"]
            R = np.eye(4)
            if j["type"] == "revolute":
                R[:3, :3] = axis_angle(j["axis"], q.get(name, 0.0))
            T[j["child"]] = Tp @ O @ R
        return (T["l_out_link"][:3, 3] + T["r_out_link"][:3, 3]) / 2  # 指尖(恢复): l_in 锚点会让指尖插地 8mm


def solve(fk, target, q0, grip, iters=400, reg=None, rw=0.0):
    q = np.array(q0, float)
    for it in range(iters):
        p0 = fk.tip(q, grip)
        err = target - p0
        if np.linalg.norm(err) < 1e-4:
            break
        J = np.zeros((3, 5))
        for k in range(5):
            qp = q.copy()
            qp[k] += 1e-4
            J[:, k] = (fk.tip(qp, grip) - p0) / 1e-4
        dq = J.T @ np.linalg.solve(J @ J.T + 1e-6 * np.eye(3), err)
        if reg is not None:
            dq -= rw * (q - reg)
        dq[4] -= 0.05 * q[4]  # 腕滚转保持近 0，避免折叠自接触位形
        dq[2] -= 0.05 * (q[2] + 1.3)  # joint3 拉向 -1.3，避开 -2.09 限位（gap-r 拟合在该族位形成立）
        q += np.clip(dq, -0.08, 0.08)
        q = np.clip(q, -2.09, 2.09)
    return q, np.linalg.norm(fk.tip(q, grip) - target)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--x", type=float, default=0.15)
    ap.add_argument("--y", type=float, default=0.0)
    ap.add_argument("--down_z", type=float, default=0.015)  # 块心高度（高刚度下无需 sag 补偿）
    ap.add_argument("--grip_open", type=float, default=1.1)
    ap.add_argument("--grip_close", type=float, default=0.32)
    ap.add_argument("--out", default=str(Path(__file__).resolve().parent / "assets/grasp_poses.json"))
    a = ap.parse_args()
    fk = FK()
    rng = np.random.default_rng(0)

    def multistart(target, grip, warm=None, near=False):
        best, be = None, 1e9
        if near and warm is not None:
            starts = [warm] + [warm + rng.normal(0, 0.15, 5) for _ in range(8)]
        else:
            starts = [np.array(HOME_RAD)] + ([warm] if warm is not None else []) + \
                     [rng.uniform(-1.5, 1.5, 5) for _ in range(24)]
        for q0 in starts:
            q, e = solve(fk, target, q0, grip, reg=warm if near else None, rw=0.05 if near else 0.0)
            if e < be:
                best, be = q, e
        return best, be

    BZ = 0.04  # sim 中 base 初始高度；FK 以 base 为原点
    q_above, e1 = multistart(np.array([a.x, a.y, 0.09 - BZ]), a.grip_open)
    q_down, e2 = multistart(np.array([a.x, a.y, a.down_z - BZ]), a.grip_open, warm=q_above, near=True)
    q_lift, e3 = multistart(np.array([a.x, a.y, 0.15 - BZ]), a.grip_close, warm=q_down, near=True)
    out = {"cube_xy": [a.x, a.y],
           "above": q_above.tolist(), "down": q_down.tolist(), "lift": q_lift.tolist(),
           "errors_mm": [e1 * 1000, e2 * 1000, e3 * 1000]}
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text(json.dumps(out, indent=2))
    print(json.dumps(out, indent=2))


if __name__ == "__main__":
    main()
