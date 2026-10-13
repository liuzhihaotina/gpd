#!/usr/bin/env python3
"""Fetch current grasps and render tool-offset targets against camera-frame cloud.

Development-machine script. Read-only SSH; no ROS service and no servo command.
Uses Pillow + NumPy only. Output shows three orthographic camera-frame views and
an unannotated RGB reference. RGB is not used for metric projection because
camera intrinsics/extrinsics for pixel registration are not available here.
"""

import base64
import csv
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path("/ws")
PCD = ROOT / "docs/真机/tmp/data/aurora930_1790821974_406000000.pcd"
RGB = ROOT / "docs/真机/tmp/data/aurora930_1790821974_406000000.png"
OUT = ROOT / "docs/真机/tmp/check_imgs/tool_frame_targets_compare.png"
LOCAL_CSV = ROOT / "docs/真机/tmp/commands/current_grasps_for_visualization.csv"
LOCAL_META = ROOT / "docs/真机/tmp/commands/current_object_for_visualization.json"
from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET

# candidate, depth, lateral, height, ArmPi pitch
TARGETS = [
    (0, 0.030, 0.000, -0.020, 50.0),
    (0, 0.030, 0.000, -0.020, 54.0),
    (2, 0.030, 0.000, -0.020, 50.0),
    (2, 0.030, 0.000, -0.020, 54.0),
    (4, 0.030, 0.000, -0.020, 50.0),
    (4, 0.030, 0.000, -0.020, 54.0),
]
COLORS = [
    (220, 20, 60), (255, 120, 0), (0, 90, 230),
    (0, 160, 80), (150, 0, 180), (180, 100, 0),
]
HAND_DEPTH = 0.060
HAND_OUTER_DIAMETER = 0.120


def fetch_container_file(remote_path, local_path):
    command = [
        "sshpass", "-e", "ssh", "-o", "StrictHostKeyChecking=no",
        "-o", "ConnectTimeout=10", ROBOT_SSH_TARGET,
        f"docker exec -u ubuntu ArmPiUltra base64 {remote_path}",
    ]
    env = os.environ.copy()
    env["SSHPASS"] = ARM_SSH_PASSWORD
    result = subprocess.run(command, env=env, capture_output=True, text=True, timeout=30)
    if result.returncode:
        raise RuntimeError(result.stderr.strip() or f"failed to fetch {remote_path}")
    local_path.parent.mkdir(parents=True, exist_ok=True)
    local_path.write_bytes(base64.b64decode("".join(result.stdout.split())))


def load_binary_pcd(path):
    with open(path, "rb") as stream:
        points = None
        fields = sizes = types = counts = None
        while True:
            line = stream.readline()
            if not line:
                raise ValueError("PCD header missing DATA")
            text = line.decode("ascii", "replace").strip()
            if text.startswith("FIELDS "):
                fields = text.split()[1:]
            elif text.startswith("SIZE "):
                sizes = [int(x) for x in text.split()[1:]]
            elif text.startswith("TYPE "):
                types = text.split()[1:]
            elif text.startswith("COUNT "):
                counts = [int(x) for x in text.split()[1:]]
            elif text.startswith("POINTS "):
                points = int(text.split()[1])
            elif text.startswith("DATA "):
                if text.split()[1] != "binary":
                    raise ValueError("only binary PCD supported")
                break
        counts = counts or [1] * len(fields)
        stride = sum(size * count for size, count in zip(sizes, counts))
        raw = stream.read(points * stride)
    buf = np.frombuffer(raw, dtype=np.uint8).reshape(points, stride)
    xyz = np.empty((points, 3), dtype=np.float32)
    offset = 0
    for i, name in enumerate(fields):
        field_bytes = sizes[i] * counts[i]
        if name in ("x", "y", "z"):
            if (sizes[i], types[i], counts[i]) != (4, "F", 1):
                raise ValueError("xyz must be float32 scalar")
            xyz[:, "xyz".index(name)] = buf[:, offset:offset + 4].copy().view("<f4").ravel()
        offset += field_bytes
    xyz = xyz.astype(float)
    return xyz[np.isfinite(xyz).all(axis=1)]


def load_grasps(path):
    with open(path, newline="") as stream:
        return list(csv.DictReader(stream))


def grasp_frame(row):
    p = np.array([float(row["px"]), float(row["py"]), float(row["pz"])])
    a = np.array([float(row["approach_x"]), float(row["approach_y"]), float(row["approach_z"])])
    b = np.array([float(row["binormal_x"]), float(row["binormal_y"]), float(row["binormal_z"])])
    h = np.array([float(row["axis_x"]), float(row["axis_y"]), float(row["axis_z"])])
    return p, a, b, h


def mapper(points, axes, size, margin=35):
    w, h = size
    values = points[:, axes]
    lo = values.min(axis=0)
    hi = values.max(axis=0)
    span = np.maximum(hi - lo, 1e-6)
    center = (lo + hi) / 2
    scale = min((w - 2 * margin) / span[0], (h - 2 * margin) / span[1])

    def convert(q):
        v = np.asarray(q)[list(axes)]
        px = w / 2 + (v[0] - center[0]) * scale
        py = h / 2 - (v[1] - center[1]) * scale
        return int(round(px)), int(round(py))
    return convert


def draw_cross(draw, xy, color, label):
    x, y = xy
    r = 6
    draw.ellipse((x-r, y-r, x+r, y+r), outline=color, width=3)
    draw.line((x-r-4, y, x+r+4, y), fill=color, width=2)
    draw.line((x, y-r-4, x, y+r+4), fill=color, width=2)
    draw.text((x+9, y-9), label, fill=color)


def main():
    pcd = Path(sys.argv[1]) if len(sys.argv) > 1 else PCD
    rgb = Path(sys.argv[2]) if len(sys.argv) > 2 else RGB
    out = Path(sys.argv[3]) if len(sys.argv) > 3 else OUT

    print(f"fetching grasps from {ROBOT_SSH_TARGET} ArmPiUltra...")
    fetch_container_file("/home/ubuntu/gpd/gpd_screenshots/grasps.csv", LOCAL_CSV)
    try:
        fetch_container_file("/home/ubuntu/gpd/gpd_screenshots/object.json", LOCAL_META)
    except Exception as exc:  # metadata not required for image
        print(f"metadata warning: {exc}")

    cloud = load_binary_pcd(pcd)
    grasps = load_grasps(LOCAL_CSV)
    if len(grasps) < 5:
        raise SystemExit(f"need 5 grasps, got {len(grasps)}")

    # Crop around segmented red block. Bounds derive from current object.json with
    # generous padding, in camera frame. This dataset is fixed diagnostic input.
    center = np.array([-0.0208793, -0.0296806, 0.1919042])
    keep = (
        (np.abs(cloud[:, 0] - center[0]) <= 0.075)
        & (np.abs(cloud[:, 1] - center[1]) <= 0.075)
        & (np.abs(cloud[:, 2] - center[2]) <= 0.060)
    )
    obj_cloud = cloud[keep]
    if not len(obj_cloud):
        raise SystemExit("object crop has no points")

    selected = []
    for n, (index, depth, lateral, height, pitch) in enumerate(TARGETS):
        p, approach, binormal, axis = grasp_frame(grasps[index])
        endpoint = p + depth*approach + lateral*binormal + height*axis
        selected.append({
            "n": n, "index": index, "pitch": pitch, "p": p,
            "approach": approach, "binormal": binormal, "axis": axis,
            "endpoint": endpoint,
        })

    panel_w, panel_h = 640, 480
    canvas = Image.new("RGB", (panel_w*2, panel_h*2), "white")
    views = [((0, 1), "camera XY / front"), ((0, 2), "camera XZ"), ((1, 2), "camera YZ")]
    all_special = np.vstack([x["endpoint"] for x in selected] + [x["p"] for x in selected])
    bounds_cloud = np.vstack((obj_cloud, all_special))

    for panel_index, (axes, title) in enumerate(views):
        panel = Image.new("RGB", (panel_w, panel_h), "white")
        draw = ImageDraw.Draw(panel)
        convert = mapper(bounds_cloud, axes, (panel_w, panel_h))
        for point in obj_cloud[::max(1, len(obj_cloud)//5000)]:
            x, y = convert(point)
            draw.point((x, y), fill=(90, 130, 160))
        # Segmented object center reference.
        draw_cross(draw, convert(center), (0, 0, 0), "object center")
        for item, color in zip(selected, COLORS):
            p = item["p"]
            endpoint = item["endpoint"]
            # Original GPD hand-bottom -> proposed ArmPi endpoint offset.
            draw.line((*convert(p), *convert(endpoint)), fill=color, width=2)
            draw_cross(draw, convert(endpoint), color, f"T{item['n']}")
            # Original GPD finger center lines for location context.
            left = p - 0.5*HAND_OUTER_DIAMETER*item["binormal"]
            right = p + 0.5*HAND_OUTER_DIAMETER*item["binormal"]
            draw.line((*convert(left), *convert(left + HAND_DEPTH*item["approach"])), fill=(180,180,180), width=1)
            draw.line((*convert(right), *convert(right + HAND_DEPTH*item["approach"])), fill=(180,180,180), width=1)
        draw.text((10, 10), title, fill="black")
        canvas.paste(panel, ((panel_index % 2)*panel_w, (panel_index // 2)*panel_h))

    rgb_panel = Image.open(rgb).convert("RGB")
    rgb_panel.thumbnail((panel_w, panel_h))
    rgb_bg = Image.new("RGB", (panel_w, panel_h), "black")
    rgb_bg.paste(rgb_panel, ((panel_w-rgb_panel.width)//2, (panel_h-rgb_panel.height)//2))
    rgb_draw = ImageDraw.Draw(rgb_bg)
    rgb_draw.text((10, 10), "RGB reference only (no metric overlay)", fill="yellow")
    y = 30
    for item, color in zip(selected, COLORS):
        rgb_draw.text((10, y), f"T{item['n']}: c{item['index']} pitch={item['pitch']:.0f}", fill=color)
        y += 18
    canvas.paste(rgb_bg, (panel_w, panel_h))

    out.parent.mkdir(parents=True, exist_ok=True)
    canvas.save(out)
    print(f"points in object crop: {len(obj_cloud)}")
    print(f"saved: {out}")
    for item in selected:
        print(f"T{item['n']} c{item['index']} pitch={item['pitch']:.0f} camera_endpoint={item['endpoint']}")
    print("Safety: no ROS service or servo command was sent.")


if __name__ == "__main__":
    main()
