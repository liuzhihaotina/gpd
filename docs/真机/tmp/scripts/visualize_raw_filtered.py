#!/usr/bin/env python3
"""Visualize RGB and filtered PCD, optionally compare against raw PCD.

With --raw: four panels (RGB/raw/filtered/overlay), real retention ratio.
Without --raw: three panels (RGB/filtered/explicit no-raw notice).
No ROS or matplotlib; only Pillow and NumPy.
"""
from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

WHITE = (245, 245, 245)
BLACK = (20, 20, 20)
GRAY = (170, 170, 170)
RED = (220, 45, 45)


def read_pcd(path: Path) -> np.ndarray:
    header = []
    with path.open("rb") as f:
        while True:
            line = f.readline()
            if not line:
                raise ValueError(f"PCD header has no DATA line: {path}")
            text = line.decode("ascii", "replace").strip()
            header.append(text)
            if text.startswith("DATA"):
                break
        payload = f.read()

    data_line = next(line for line in header if line.startswith("DATA "))
    if data_line.lower() != "data binary":
        raise ValueError(f"Only DATA binary PCD is supported: {path}")

    def values(prefix):
        line = next((line for line in header if line.startswith(prefix)), None)
        if line is None:
            raise ValueError(f"Missing {prefix}: {path}")
        return line.split()[1:]

    fields = values("FIELDS")
    sizes = [int(x) for x in values("SIZE")]
    types = values("TYPE")
    counts = [int(x) for x in values("COUNT")] if any(x.startswith("COUNT ") for x in header) else [1] * len(fields)
    points_line = next((x for x in header if x.startswith("POINTS ")), None)
    width_line = next((x for x in header if x.startswith("WIDTH ")), None)
    point_count = int(points_line.split()[1] if points_line else width_line.split()[1])
    step_line = next((x for x in header if x.startswith("POINT_STEP ")), None)
    point_step = int(step_line.split()[1]) if step_line else sum(s * c for s, c in zip(sizes, counts))

    offsets = {}
    offset = 0
    for name, size, count in zip(fields, sizes, counts):
        offsets[name] = offset
        offset += size * count

    xyz = np.empty((point_count, 3), dtype=np.float64)
    for col, name in enumerate(("x", "y", "z")):
        i = fields.index(name)
        size = sizes[i]
        if types[i] != "F" or size not in (4, 8):
            raise ValueError(f"XYZ field {name} is not float32/float64")
        dtype = "<f4" if size == 4 else "<f8"
        values_array = np.ndarray(
            shape=(point_count,), dtype=dtype, buffer=payload,
            offset=offsets[name], strides=(point_step,),
        )
        xyz[:, col] = values_array
    return xyz[np.isfinite(xyz).all(axis=1)]


def font(size):
    try:
        return ImageFont.truetype("DejaVuSans.ttf", size)
    except OSError:
        return ImageFont.load_default()


def panel(draw, box, title):
    x0, y0, x1, y1 = box
    draw.rectangle(box, fill=WHITE, outline=(90, 90, 90), width=2)
    draw.text((x0 + 12, y0 + 8), title, fill=BLACK, font=font(24))
    return x0 + 14, y0 + 45, x1 - 14, y1 - 14


def get_limits(*clouds):
    points = np.vstack(clouds)
    lo, hi = points.min(0), points.max(0)
    return lo - np.maximum(hi - lo, 1e-6) * 0.05, hi + np.maximum(hi - lo, 1e-6) * 0.05


def project(points, box, lo, hi):
    x0, y0, x1, y1 = box
    px = x0 + ((points[:, 0] - lo[0]) / max(hi[0] - lo[0], 1e-9) * (x1 - x0 - 1)).astype(np.int32)
    py = y1 - 1 - ((points[:, 2] - lo[2]) / max(hi[2] - lo[2], 1e-9) * (y1 - y0 - 1)).astype(np.int32)
    keep = (px >= x0) & (px < x1) & (py >= y0) & (py < y1)
    return px[keep], py[keep]


def draw_points(draw, points, box, lo, hi, color):
    px, py = project(points, box, lo, hi)
    if len(px) > 180_000:
        take = np.linspace(0, len(px) - 1, 180_000, dtype=np.int64)
        px, py = px[take], py[take]
    draw.point(list(zip(px.tolist(), py.tolist())), fill=color)


def draw_cloud(draw, points, box, lo, hi, title, color):
    inner = panel(draw, box, title)
    draw.rectangle(inner, outline=(180, 180, 180), width=1)
    draw_points(draw, points, inner, lo, hi, color)
    draw.text((inner[0] + 4, inner[1] + 2), f"X {lo[0]:.3f}..{hi[0]:.3f}", fill=BLACK, font=font(13))
    draw.text((inner[0] + 4, inner[1] + 18), f"Z {lo[2]:.3f}..{hi[2]:.3f}", fill=BLACK, font=font(13))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--rgb", required=True, type=Path)
    ap.add_argument("--raw", type=Path, help="optional raw PCD")
    ap.add_argument("--filtered", required=True, type=Path)
    ap.add_argument("--output", required=True, type=Path)
    args = ap.parse_args()

    for path in (args.rgb, args.filtered):
        if not path.is_file():
            ap.error(f"file not found: {path}")
    if args.raw is not None and not args.raw.is_file():
        ap.error(f"file not found: {args.raw}")

    rgb = Image.open(args.rgb).convert("RGB")
    filtered = read_pcd(args.filtered)
    raw = read_pcd(args.raw) if args.raw is not None else None
    if not len(filtered) or (raw is not None and not len(raw)):
        ap.error("PCD contains no finite XYZ points")

    comparison = raw is not None
    lo, hi = get_limits(raw, filtered) if comparison else get_limits(filtered)
    width, height = (1600, 1100) if comparison else (1600, 800)
    canvas = Image.new("RGB", (width, height), (225, 225, 225))
    draw = ImageDraw.Draw(canvas)

    if comparison:
        title = "RGB / raw / filtered point-cloud check"
        subtitle = f"raw={len(raw):,}  filtered={len(filtered):,}  keep={len(filtered)/len(raw):.2%}"
    else:
        title = "RGB / filtered point-cloud check (raw PCD unavailable)"
        subtitle = f"filtered={len(filtered):,}  raw/filtered comparison unavailable"
    draw.text((24, 18), title, fill=BLACK, font=font(30))
    draw.text((24, 55), subtitle, fill=BLACK, font=font(19))

    if comparison:
        boxes = [(20, 95, 780, 590), (820, 95, 1580, 590), (20, 620, 780, 1035), (820, 620, 1580, 1035)]
    else:
        boxes = [(20, 95, 780, 590), (820, 95, 1580, 590), (20, 620, 1580, 770)]

    inner = panel(draw, boxes[0], f"RGB ({rgb.width}x{rgb.height})")
    rgb.thumbnail((inner[2] - inner[0], inner[3] - inner[1]))
    canvas.paste(rgb, (inner[0], inner[1]))

    if comparison:
        draw_cloud(draw, raw, boxes[1], lo, hi, f"raw PCD ({len(raw):,} points)", GRAY)
        draw_cloud(draw, filtered, boxes[2], lo, hi, f"filtered PCD ({len(filtered):,} points)", RED)
        inner = panel(draw, boxes[3], "overlay: raw gray / filtered red")
        draw_points(draw, raw, inner, lo, hi, GRAY)
        draw_points(draw, filtered, inner, lo, hi, RED)
        draw.text((inner[0] + 8, inner[1] + 8), "X/Z projection; same limits", fill=BLACK, font=font(16))
        stats = f"raw min {np.round(raw.min(0), 4)} max {np.round(raw.max(0), 4)}\nfiltered min {np.round(filtered.min(0), 4)} max {np.round(filtered.max(0), 4)}"
    else:
        draw_cloud(draw, filtered, boxes[1], lo, hi, f"filtered PCD ({len(filtered):,} points)", RED)
        inner = panel(draw, boxes[2], "No raw PCD: filtered-only mode")
        draw.text((inner[0] + 24, inner[1] + 20), "No raw PCD supplied.", fill=BLACK, font=font(28))
        draw.text((inner[0] + 24, inner[1] + 70), "This image cannot measure filter retention.", fill=BLACK, font=font(22))
        stats = f"filtered min {np.round(filtered.min(0), 4)} max {np.round(filtered.max(0), 4)}"

    draw.text((24, height - 35), stats, fill=BLACK, font=font(16))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    canvas.save(args.output)
    print(f"saved: {args.output}")
    print(f"rgb: {rgb.width}x{rgb.height}")
    print(f"filtered: {len(filtered)} points")
    if comparison:
        print(f"raw: {len(raw)} points")
        print(f"keep ratio: {len(filtered)/len(raw):.2%}")
    else:
        print("raw: unavailable; no retention ratio")


if __name__ == "__main__":
    main()
