#!/usr/bin/env python3
"""Generate final offline grasp report. No ROS service, no servo command."""
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path("/ws")
GRASPS = ROOT / "docs/真机/tmp/commands/current_grasps_for_visualization.csv"
META = ROOT / "docs/真机/tmp/commands/current_object_for_visualization.json"
OUT = ROOT / "docs/真机/tmp/docs/最终候选离线报告.md"

ENDPOINT = np.array([
    [0.5403023059, 0.0, 0.8414709848, 0.13112335668766778],
    [0.0, 1.0, 0.0, 0.0],
    [-0.8414709848, 0.0, 0.5403023059, 0.10164082547783326],
    [0.0, 0.0, 0.0, 1.0],
])
HAND2CAM = np.array([
    [-0.05562848879263549, 0.11988811773435987, 0.9912276784174057, -0.10559407179331687],
    [-0.9912190165384509, -0.1259076443150744, -0.04039958360645368, 0.007343837365054893],
    [0.119959711933606, -0.9847710923504716, 0.12583943413598653, 0.03498082170764597],
    [0.0, 0.0, 0.0, 1.0],
])
T = ENDPOINT @ HAND2CAM
TOOL_DEPTH = 0.030
TOOL_HEIGHT = -0.020
OBJECT_WIDTH = 0.0273147
PITCH = 50.0
ID2 = 440


def frame(row):
    p = np.array([float(row[k]) for k in ("px", "py", "pz")])
    a = np.array([float(row[k]) for k in ("approach_x", "approach_y", "approach_z")])
    b = np.array([float(row[k]) for k in ("binormal_x", "binormal_y", "binormal_z")])
    z = np.array([float(row[k]) for k in ("axis_x", "axis_y", "axis_z")])
    return p, np.column_stack((a, b, z))


def fmt(v):
    return "[" + ", ".join(f"{x:.6f}" for x in v) + "]"


def main():
    with GRASPS.open(newline="") as f:
        grasps = list(csv.DictReader(f))
    metadata = json.loads(META.read_text()) if META.exists() else {}
    rows = []
    for row in grasps:
        p_cam, R_cam = frame(row)
        T_cam = np.eye(4)
        T_cam[:3, :3] = R_cam
        T_cam[:3, 3] = p_cam
        T_base = T @ T_cam
        raw = T_base[:3, 3]
        R_base = T[:3, :3] @ R_cam
        target = raw + TOOL_DEPTH * R_base[:, 0] + TOOL_HEIGHT * R_base[:, 2]
        width = float(row["grasp_width"]) 
        rows.append((int(row["index"]), raw, target, width, R_base[:, 0], R_base[:, 1], float(row["score"])))

    lines = [
        "# 最终候选离线报告",
        "",
        "> 只读离线计算。未调用 ROS service，未发布 `/servo_controller`，未移动机械臂。",
        "",
        "## 当前拟定模型",
        "",
        "```text",
        "target_base = raw_base + 30mm * approach - 20mm * axis",
        "ArmPi pitch = 50°",
        "ID2 = 440（FK binormal 匹配误差约0.37°）",
        "```",
        "",
        "## 候选比较",
        "",
        "| index | raw base | proposed target | width | GPD score | 状态 |",
        "|---:|---|---|---:|---:|---|",
    ]
    for index, raw, target, width, approach, binormal, score in rows:
        if index == 0:
            status = "首选研究对象；尚不可直接抓"
        elif index == 2:
            status = "备选；roll_lost较大"
        elif index == 4:
            status = "位置可看；width余量不足"
        else:
            status = "暂不选"
        lines.append(f"| {index} | `{fmt(raw)}` | `{fmt(target)}` | {width*1000:.1f}mm | {score:.1f} | {status} |")
    lines += [
        "",
        "## 当前首选：candidate 0",
        "",
        "```text",
        "ArmPi pitch = 50°",
        "ID2 = 440",
        "GPD width ≈ 28.0mm",
        f"分割估计物体宽度 ≈ {OBJECT_WIDTH*1000:.1f}mm",
        "roll_lost ≈ 37°",
        "```",
        "",
        "## 阻塞项",
        "",
        "当前不能直接抓取，原因：",
        "",
        "1. `target_base` 使用 `depth=30mm,height=-20mm` 假设，不是正式 TCP 标定结果。",
        "2. 指尖实测左右仍约右偏 3mm；该误差未写入手眼矩阵。",
        "3. C0 GPD width 约 28.0mm，只比物体估计宽 0.7mm。",
        "4. `roll_lost≈37°`，5-DOF 姿态仍有降维误差。",
        "5. 尚未把预抓取点、最终抓取点、闭合和抬升组成安全流程。",
        "",
        "## 已确认",
        "",
        "```text",
        "+X ≈ 纸面前方",
        "+Y ≈ 纸面左方",
        "ID2减小 ≈ 逆时针，ID2增大 ≈ 顺时针",
        "ID2=440 对 candidate 0 的 GPD binormal 匹配误差约0.37°",
        "FK/舵机位置执行误差约0.3mm",
        "```",
        "",
        "## 当前禁止",
        "",
        "```text",
        "不修改 camera_info.yaml",
        "不把 +Y 7mm 写入 OFFSET",
        "不直接运行 candidate 0 抓取",
        "不闭合 ID1",
        "不把当前 depth=30mm 当正式TCP参数",
        "```",
        "",
        "## 下一步",
        "",
        "先制作低速两段动作方案：",
        "",
        "```text",
        "1. 预抓取点：目标上方安全高度，ID2=440，夹爪张开",
        "2. 最终点：只下降/接近小距离，人工确认后才执行",
        "3. 不自动闭合；先观察夹爪两指是否包住木块",
        "4. 位置确认后才单独闭合 ID1",
        "5. 不自动抬升、不自动回home",
        "```",
        "",
        "当前建议：先不动作，先审阅本报告和交互式3D图。",
    ]
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"saved {OUT}")
    print("No ROS or servo command was used.")


if __name__ == "__main__":
    main()
