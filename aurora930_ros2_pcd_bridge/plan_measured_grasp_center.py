#!/usr/bin/env python3
"""Plan object-center grasp height from measured physical height.

Offline only. Does not call ROS and does not publish servo commands.

Reference pose must be a measured object-top/tool reference in the same base
frame. Physical height is not inferred from segmented cloud bbox size[2].
"""
import argparse
import json
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--top-pose", nargs=3, type=float, required=True,
                        metavar=("X", "Y", "Z"),
                        help="reference pose at object top, metres, base frame")
    parser.add_argument("--object-height", type=float,
                        help="measured physical height in metres")
    parser.add_argument("--metadata",
                        help="metadata JSON containing measured_object_height")
    parser.add_argument("--center-offset", type=float, default=0.0,
                        help="additional calibrated TCP/指尖 offset in metres")
    args = parser.parse_args()

    if args.object_height is not None and args.metadata:
        parser.error("--object-height 与 --metadata 二选一")
    height_source = "argument"
    height = args.object_height
    if args.metadata:
        try:
            data = json.loads(open(args.metadata, encoding="utf-8").read())
            height = data.get("measured_object_height")
            height_source = data.get("height_source", "metadata")
        except (OSError, json.JSONDecodeError) as exc:
            parser.error(f"读取 metadata 失败: {exc}")
    if height is None:
        parser.error("需要 --object-height 或 metadata.measured_object_height")
    if not 0.001 <= height <= 0.300:
        parser.error("物体高度必须在0.001~0.300m")
    if not -0.100 <= args.center_offset <= 0.100:
        parser.error("--center-offset 必须在-0.100~0.100m")

    x, y, top_z = args.top_pose
    center_z = top_z - height / 2.0 + args.center_offset
    result = {
        "reference": "object_top",
        "height_source": height_source,
        "measured_object_height_m": height,
        "center_drop_m": height / 2.0,
        "center_offset_m": args.center_offset,
        "target_pose": [x, y, center_z],
        "servo_command_sent": False,
    }
    print(json.dumps(result, ensure_ascii=False, indent=2))
    print(
        f"center target: x={x:.6f} y={y:.6f} z={center_z:.6f} "
        f"(drop={height * 500:.2f}mm, offset={args.center_offset * 1000:.2f}mm)",
        file=sys.stderr,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
