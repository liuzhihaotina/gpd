#!/usr/bin/env python3
"""Read-only multi-frame RGB/depth fusion for red object.

Assumes SDK align_mode=true: RGB/depth images share pixel grid. Reports
red-component depth validity and robust depth statistics. No robot commands.
"""
import json
import time
from pathlib import Path

import numpy as np
import rclpy
from sensor_msgs.msg import Image


def largest_component(mask):
    h, w = mask.shape
    seen = np.zeros_like(mask, dtype=bool)
    best = []
    for sy, sx in zip(*np.where(mask)):
        if seen[sy, sx]:
            continue
        stack = [(int(sy), int(sx))]
        seen[sy, sx] = True
        component = []
        while stack:
            y, x = stack.pop()
            component.append((y, x))
            for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                ny, nx = y + dy, x + dx
                if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not seen[ny, nx]:
                    seen[ny, nx] = True
                    stack.append((ny, nx))
        if len(component) > len(best):
            best = component
    result = np.zeros_like(mask, dtype=bool)
    if best:
        y, x = zip(*best)
        result[np.asarray(y), np.asarray(x)] = True
    return result


def main():
    frames_target = 20
    timeout = 45.0
    rclpy.init()
    node = rclpy.create_node("multiframe_red_depth_fusion")
    messages = {}
    arrival = {}
    last_stamp = None
    samples = []

    def callback(key):
        def receive(message):
            messages[key] = message
            arrival[key] = time.monotonic()
        return receive

    node.create_subscription(Image, "/depth_cam/rgb/image_raw", callback("rgb"), 10)
    node.create_subscription(Image, "/depth_cam/depth/image_raw", callback("depth"), 10)
    deadline = time.monotonic() + timeout
    try:
        while time.monotonic() < deadline and len(samples) < frames_target:
            rclpy.spin_once(node, timeout_sec=0.1)
            if len(messages) < 2 or abs(arrival["rgb"] - arrival["depth"]) > 0.08:
                continue
            rgb = messages["rgb"]
            depth = messages["depth"]
            stamp = (rgb.header.stamp.sec, rgb.header.stamp.nanosec)
            if stamp == last_stamp:
                continue
            last_stamp = stamp
            image = np.ndarray(
                (rgb.height, rgb.width, 3), dtype=np.uint8,
                buffer=rgb.data, strides=(rgb.step, 3, 1),
            ).astype(float)
            if rgb.encoding == "bgr8":
                image = image[:, :, ::-1]
            red, green, blue = image[:, :, 0], image[:, :, 1], image[:, :, 2]
            red_mask = largest_component(
                (red > 90) & (red > 1.35 * green) &
                (red > 1.35 * blue) & ((red - green) > 25)
            )
            if red_mask.sum() < 100:
                continue
            if depth.encoding not in ("mono16", "16UC1"):
                raise RuntimeError(f"unexpected depth encoding: {depth.encoding}")
            dtype = ">u2" if depth.is_bigendian else "<u2"
            depth_image = np.ndarray(
                (depth.height, depth.width), dtype=dtype,
                buffer=depth.data, strides=(depth.step, 2),
            ).astype(float) * 0.001
            if depth_image.shape != red_mask.shape:
                raise RuntimeError("RGB/depth resolution mismatch")
            values = depth_image[red_mask]
            valid = np.isfinite(values) & (values > 0)
            y, x = np.where(red_mask)
            valid_y, valid_x = y[valid], x[valid]
            row = {
                "frame": len(samples) + 1,
                "red_pixels": int(len(values)),
                "valid_pixels": int(valid.sum()),
                "valid_fraction": float(valid.mean()),
                "valid_depth_percentiles_m": (
                    np.percentile(values[valid], [10, 50, 90]).tolist()
                    if valid.any() else []
                ),
                "valid_pixel_bbox": (
                    [int(valid_x.min()), int(valid_y.min()), int(valid_x.max()), int(valid_y.max())]
                    if valid.any() else []
                ),
            }
            samples.append({"depth": depth_image, "mask": red_mask, "row": row})
            print(json.dumps(row), flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    if not samples:
        raise SystemExit("no valid RGB/depth samples")
    # Robust fusion: median depth per pixel over frames, only where depth exists.
    stack = np.stack([s["depth"] for s in samples], axis=0)
    masks = np.stack([s["mask"] for s in samples], axis=0)
    valid_stack = (stack > 0) & np.isfinite(stack) & masks
    count = valid_stack.sum(axis=0)
    fused = np.full(count.shape, np.nan, dtype=float)
    for y, x in zip(*np.where(count > 0)):
        vals = stack[:, y, x][valid_stack[:, y, x]]
        fused[y, x] = float(np.median(vals))
    red_union = masks.any(axis=0)
    fused_valid = np.isfinite(fused) & red_union
    all_values = fused[fused_valid]
    summary = {
        "frames": len(samples),
        "mean_single_frame_valid_fraction": float(np.mean([s["row"]["valid_fraction"] for s in samples])),
        "fused_union_red_pixels": int(red_union.sum()),
        "fused_valid_pixels": int(fused_valid.sum()),
        "fused_valid_fraction": float(fused_valid.sum() / max(red_union.sum(), 1)),
        "fused_depth_percentiles_m": np.percentile(all_values, [10, 50, 90]).tolist() if len(all_values) else [],
        "fused_pixel_bbox": [],
        "servo_command_sent": False,
    }
    yy, xx = np.where(fused_valid)
    summary["fused_pixel_bbox"] = [int(xx.min()), int(yy.min()), int(xx.max()), int(yy.max())] if len(xx) else []
    print("SUMMARY " + json.dumps(summary, ensure_ascii=False), flush=True)
    Path("/tmp/multiframe_red_depth_fusion.json").write_text(
        json.dumps({"samples": [s["row"] for s in samples], "summary": summary}, indent=2) + "\n",
        encoding="utf-8",
    )


if __name__ == "__main__":
    main()
