#!/usr/bin/env python3
"""Sample red RGB ROI depth validity over several frames. Read-only ROS tool."""
import argparse
import json
import time

import numpy as np
import rclpy
from sensor_msgs.msg import Image


def largest_component(mask):
    seen = np.zeros(mask.shape, bool)
    best = []
    height, width = mask.shape
    for start_y, start_x in zip(*np.where(mask)):
        if seen[start_y, start_x]:
            continue
        stack = [(int(start_y), int(start_x))]
        seen[start_y, start_x] = True
        component = []
        while stack:
            y, x = stack.pop()
            component.append((y, x))
            for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                ny, nx = y + dy, x + dx
                if (0 <= ny < height and 0 <= nx < width and mask[ny, nx]
                        and not seen[ny, nx]):
                    seen[ny, nx] = True
                    stack.append((ny, nx))
        if len(component) > len(best):
            best = component
    return np.asarray(best, dtype=np.int32)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--frames", type=int, default=8)
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument("--label", default="sample")
    args = parser.parse_args()

    rclpy.init()
    node = rclpy.create_node("sample_red_depth_validity")
    messages = {}
    arrivals = {}
    rows = []
    last_stamp = None

    def callback(key):
        def receive(message):
            messages[key] = message
            arrivals[key] = time.monotonic()
        return receive

    node.create_subscription(Image, "/depth_cam/rgb/image_raw", callback("rgb"), 10)
    node.create_subscription(Image, "/depth_cam/depth/image_raw", callback("depth"), 10)
    deadline = time.monotonic() + args.timeout
    try:
        while time.monotonic() < deadline and len(rows) < args.frames:
            rclpy.spin_once(node, timeout_sec=0.1)
            if len(messages) < 2 or abs(arrivals["rgb"] - arrivals["depth"]) > 0.08:
                continue
            rgb = messages["rgb"]
            depth = messages["depth"]
            stamp = (rgb.header.stamp.sec, rgb.header.stamp.nanosec)
            if stamp == last_stamp:
                continue
            last_stamp = stamp
            if rgb.encoding not in ("rgb8", "bgr8"):
                raise RuntimeError(f"unexpected RGB encoding {rgb.encoding}")
            if depth.encoding not in ("mono16", "16UC1"):
                raise RuntimeError(f"unexpected depth encoding {depth.encoding}")
            image = np.ndarray(
                (rgb.height, rgb.width, 3), dtype=np.uint8,
                buffer=rgb.data, strides=(rgb.step, 3, 1),
            ).astype(np.float32)
            if rgb.encoding == "bgr8":
                image = image[:, :, ::-1]
            red, green, blue = image[:, :, 0], image[:, :, 1], image[:, :, 2]
            mask = ((red > 90) & (red > 1.35 * green) &
                    (red > 1.35 * blue) & ((red - green) > 25))
            component = largest_component(mask)
            if len(component) < 100 or (depth.height, depth.width) != mask.shape:
                continue
            dtype = ">u2" if depth.is_bigendian else "<u2"
            depth_image = np.ndarray(
                (depth.height, depth.width), dtype=dtype,
                buffer=depth.data, strides=(depth.step, 2),
            )
            values = depth_image[component[:, 0], component[:, 1]]
            valid = values > 0
            row = {
                "frame": len(rows) + 1,
                "red_pixels": int(len(values)),
                "valid_pixels": int(valid.sum()),
                "valid_fraction": float(valid.mean()),
                "depth_mm_p10_p50_p90": (
                    np.percentile(values[valid], [10, 50, 90]).tolist()
                    if valid.any() else []
                ),
                "receipt_gap_s": float(abs(arrivals["rgb"] - arrivals["depth"])),
            }
            rows.append(row)
            print(json.dumps(row), flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    if len(rows) < args.frames:
        raise SystemExit(f"only collected {len(rows)}/{args.frames} frames")
    fractions = np.asarray([row["valid_fraction"] for row in rows])
    summary = {
        "label": args.label,
        "frames": len(rows),
        "mean_valid_fraction": float(fractions.mean()),
        "std_valid_fraction": float(fractions.std()),
        "min_valid_fraction": float(fractions.min()),
        "max_valid_fraction": float(fractions.max()),
        "servo_command_sent": False,
    }
    print("SUMMARY " + json.dumps(summary), flush=True)


if __name__ == "__main__":
    main()
