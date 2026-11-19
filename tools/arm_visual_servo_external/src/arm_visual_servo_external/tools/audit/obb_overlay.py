#!/usr/bin/env python3
"""Draw a selected OBB top rectangle on the source RGB image. Offline only."""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--result', type=Path, required=True)
    ap.add_argument('--image', type=Path, required=True)
    ap.add_argument('--output', type=Path, required=True)
    ap.add_argument('--fx', type=float, default=418.42498779296875)
    ap.add_argument('--fy', type=float, default=419.2416687011719)
    ap.add_argument('--cx', type=float, default=328.4870910644531)
    ap.add_argument('--cy', type=float, default=183.36000061035156)
    ap.add_argument('--width', type=int, default=3)
    args = ap.parse_args(argv)
    data = json.loads(args.result.read_text(encoding='utf-8'))
    selected = data.get('selected')
    if not selected:
        raise SystemExit('result has no selected OBB')
    obb = selected['obb']
    center = np.asarray(obb['top_center_xyz'], dtype=float)
    a1 = np.asarray(obb['long_axis_xyz'], dtype=float)
    a2 = np.asarray(obb['short_axis_xyz'], dtype=float)
    hl, hs = obb['long_side_m'] / 2.0, obb['short_side_m'] / 2.0
    corners = np.asarray([
        center - a1 * hl - a2 * hs,
        center + a1 * hl - a2 * hs,
        center + a1 * hl + a2 * hs,
        center - a1 * hl + a2 * hs,
    ])
    K = np.asarray([[args.fx, 0.0, args.cx],
                    [0.0, args.fy, args.cy],
                    [0.0, 0.0, 1.0]])
    uv = []
    for q in corners:
        p = K @ q
        if p[2] <= 1e-9:
            raise SystemExit('OBB corner behind camera')
        uv.append((float(p[0] / p[2]), float(p[1] / p[2])))
    image = Image.open(args.image).convert('RGB')
    draw = ImageDraw.Draw(image)
    draw.polygon(uv, outline=(0, 255, 0), width=args.width)
    for u, v in uv:
        draw.ellipse([u - 4, v - 4, u + 4, v + 4], fill=(0, 255, 0))
    draw.text((8, 8), f"OBB top {obb['long_side_m']*1000:.1f} x "
                       f"{obb['short_side_m']*1000:.1f} mm, "
                       f"h={obb['height_m']*1000:.1f} mm",
              fill=(0, 255, 0))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    image.save(args.output)
    print(json.dumps({'output': str(args.output), 'uv': uv}, indent=2))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
