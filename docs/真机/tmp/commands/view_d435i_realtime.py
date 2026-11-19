#!/usr/bin/env python3
"""Realtime D435i RGB/depth viewer without OpenCV.

Uses Tkinter + Pillow, so it works with NumPy 2 environments whose cv2 was
built against NumPy 1.x. No robot or camera parameter commands are issued.
Mouse drag on the RGB panel selects a table/support ROI.
Keys: s save snapshot+ROI, r reset ROI, m toggle red mask, q/Esc quit.
"""
import argparse
import json
import time
from pathlib import Path
import tkinter as tk

import numpy as np
from PIL import Image, ImageDraw, ImageTk
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image as RosImage


class Viewer:
    def __init__(self, output_dir: Path, min_depth: float, max_depth: float):
        self.output_dir = output_dir
        self.min_depth = min_depth
        self.max_depth = max_depth
        self.rgb = None
        self.depth_m = None
        self.rgb_stamp = None
        self.depth_stamp = None
        self.pair_delta_ms = None
        self.pair_mode = 'none'
        self.rgb_cache = {}
        self.depth_cache = {}
        self.roi = None
        self.drag_start = None
        self.dragging = False
        self.show_mask = True
        self.last_frame = None

    @staticmethod
    def rgb_array(msg):
        if msg.encoding not in ('rgb8', 'bgr8'):
            raise ValueError(f'unsupported RGB encoding: {msg.encoding}')
        image = np.ndarray((msg.height, msg.width, 3), np.uint8,
                           buffer=msg.data, strides=(msg.step, 3, 1)).copy()
        return image[:, :, ::-1] if msg.encoding == 'bgr8' else image

    @staticmethod
    def depth_array(msg):
        if msg.encoding == '32FC1':
            dtype = '>f4' if msg.is_bigendian else '<f4'
            return np.ndarray((msg.height, msg.width), dtype,
                              buffer=msg.data, strides=(msg.step, 4)).copy()
        if msg.encoding not in ('mono16', '16UC1'):
            raise ValueError(f'unsupported depth encoding: {msg.encoding}')
        dtype = '>u2' if msg.is_bigendian else '<u2'
        return (np.ndarray((msg.height, msg.width), dtype,
                           buffer=msg.data, strides=(msg.step, 2)).copy()
                .astype(np.float32) / 1000.0)

    @staticmethod
    def stamp(msg):
        return (msg.header.stamp.sec, msg.header.stamp.nanosec)

    @staticmethod
    def red_mask(image):
        r, g, b = image.astype(np.float32).transpose(2, 0, 1)
        seed = (r > 90) & (r > 1.35 * g) & (r > 1.35 * b) & ((r - g) > 25)
        h, w = seed.shape
        seen = np.zeros(seed.shape, bool)
        best = []
        for sy, sx in zip(*np.where(seed)):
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
                    if (0 <= ny < h and 0 <= nx < w and seed[ny, nx]
                            and not seen[ny, nx]):
                        seen[ny, nx] = True
                        stack.append((ny, nx))
            if len(component) > len(best):
                best = component
        mask = np.zeros(seed.shape, bool)
        if best:
            yy, xx = np.asarray(best).T
            mask[yy, xx] = True
        return mask

    @staticmethod
    def stamp_seconds(value):
        return value[0] + value[1] * 1e-9

    def trim_cache(self, cache):
        while len(cache) > 12:
            del cache[min(cache, key=self.stamp_seconds)]

    def select_pair(self):
        if not self.rgb_cache or not self.depth_cache:
            return False
        common = set(self.rgb_cache).intersection(self.depth_cache)
        if common:
            rgb_stamp = max(common, key=self.stamp_seconds)
            depth_stamp = rgb_stamp
            mode = 'exact'
        else:
            rgb_stamp = max(self.rgb_cache, key=self.stamp_seconds)
            depth_stamp = min(
                self.depth_cache,
                key=lambda s: abs(self.stamp_seconds(s) -
                                  self.stamp_seconds(rgb_stamp)))
            delta = abs(self.stamp_seconds(depth_stamp) -
                        self.stamp_seconds(rgb_stamp))
            if delta > 0.05:
                return False
            mode = 'nearest'
        self.rgb = self.rgb_cache[rgb_stamp]
        self.depth_m = self.depth_cache[depth_stamp]
        self.rgb_stamp = rgb_stamp
        self.depth_stamp = depth_stamp
        self.pair_delta_ms = 1000 * abs(
            self.stamp_seconds(depth_stamp) - self.stamp_seconds(rgb_stamp))
        self.pair_mode = mode
        return True

    def receive_rgb(self, msg):
        try:
            stamp = self.stamp(msg)
            self.rgb_cache[stamp] = self.rgb_array(msg)
            self.trim_cache(self.rgb_cache)
        except Exception as exc:
            print(f'RGB decode error: {exc}')

    def receive_depth(self, msg):
        try:
            stamp = self.stamp(msg)
            self.depth_cache[stamp] = self.depth_array(msg)
            self.trim_cache(self.depth_cache)
        except Exception as exc:
            print(f'depth decode error: {exc}')

    def depth_image(self):
        depth = self.depth_m
        valid = np.isfinite(depth) & (depth >= self.min_depth) & (depth <= self.max_depth)
        t = np.zeros(depth.shape, np.float32)
        t[valid] = np.clip(
            (depth[valid] - self.min_depth) /
            (self.max_depth - self.min_depth), 0, 1)
        # Simple blue-cyan-yellow-red ramp. Invalid pixels are dark gray.
        stops = np.array([[35, 35, 110], [0, 180, 220], [80, 220, 80],
                          [255, 220, 0], [180, 20, 20]], dtype=np.float32)
        pos = t * (len(stops) - 1)
        lo = np.floor(pos).astype(int).clip(0, len(stops) - 2)
        frac = (pos - lo)[..., None]
        color = stops[lo] * (1 - frac) + stops[lo + 1] * frac
        color = np.clip(color, 0, 255).astype(np.uint8)
        color[~valid] = (45, 45, 45)
        return color, valid

    def render(self):
        if not self.select_pair():
            return None
        rgb = self.rgb.copy()
        depth, valid = self.depth_image()
        mask = self.red_mask(rgb)
        if self.show_mask:
            rgb[mask] = (0.55 * rgb[mask] +
                         0.45 * np.array([0, 255, 0])).astype(np.uint8)
        yy, xx = np.where(mask)
        draw_rgb = ImageDraw.Draw(Image.fromarray(rgb))
        # Keep drawing through PIL so no cv2 import is needed.
        rgb_image = Image.fromarray(rgb)
        draw_rgb = ImageDraw.Draw(rgb_image)
        if len(xx):
            draw_rgb.rectangle((int(xx.min()), int(yy.min()),
                                int(xx.max()), int(yy.max())),
                               outline=(255, 255, 0), width=2)
            cx, cy = int(xx.mean()), int(yy.mean())
            draw_rgb.line((cx - 9, cy, cx + 9, cy), fill=(255, 255, 0), width=2)
            draw_rgb.line((cx, cy - 9, cx, cy + 9), fill=(255, 255, 0), width=2)
        if self.roi is not None:
            x0, y0, x1, y1 = self.roi
            draw_rgb.rectangle((x0, y0, x1, y1), outline=(255, 120, 0), width=2)
            rv = valid[y0:y1 + 1, x0:x1 + 1]
            draw_rgb.text((x0, max(0, y0 - 18)),
                          f'ROI valid={100 * rv.mean():.1f}%', fill=(255, 120, 0))
            # Depth ROI is drawn below after depth_image is created.
        draw_rgb.text((8, 8),
                      f'RGB {rgb.shape[1]}x{rgb.shape[0]} '
                      f'pair={self.pair_mode} dt={self.pair_delta_ms:.1f}ms '
                      f'mask={int(mask.sum())}', fill=(255, 255, 255),
                      stroke_width=2, stroke_fill=(0, 0, 0))
        draw_rgb.text((8, rgb.shape[0] - 22),
                      'drag=table ROI  s=save  r=reset  m=mask  q=quit',
                      fill=(255, 255, 255), stroke_width=2, stroke_fill=(0, 0, 0))
        depth_image = Image.fromarray(depth)
        draw_depth = ImageDraw.Draw(depth_image)
        if self.roi is not None:
            x0, y0, x1, y1 = self.roi
            draw_depth.rectangle((x0, y0, x1, y1), outline=(255, 120, 0), width=2)
        draw_depth.text((8, 8),
                        f'Depth {self.min_depth:.2f}-{self.max_depth:.2f}m '
                        f'valid={100 * valid.mean():.1f}%', fill=(255, 255, 255),
                        stroke_width=2, stroke_fill=(0, 0, 0))
        frame = Image.new('RGB', (rgb_image.width + depth_image.width,
                                  rgb_image.height))
        frame.paste(rgb_image, (0, 0))
        frame.paste(depth_image, (rgb_image.width, 0))
        self.last_frame = frame
        return frame

    def normalized_roi(self, a, b):
        x0, x1 = sorted((a[0], b[0]))
        y0, y1 = sorted((a[1], b[1]))
        if x1 - x0 < 4 or y1 - y0 < 4:
            return None
        return [x0, y0, x1, y1]

    def save(self):
        if self.rgb is None or self.depth_m is None or self.last_frame is None:
            return
        self.output_dir.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime('%Y%m%d_%H%M%S')
        rgb_path = self.output_dir / f'{stamp}_rgb.png'
        depth_path = self.output_dir / f'{stamp}_depth_m.npy'
        overlay_path = self.output_dir / f'{stamp}_view.png'
        Image.fromarray(self.rgb).save(rgb_path)
        np.save(depth_path, self.depth_m)
        self.last_frame.save(overlay_path)
        data = {
            'rgb_stamp': list(self.rgb_stamp) if self.rgb_stamp else None,
            'depth_stamp': list(self.depth_stamp) if self.depth_stamp else None,
            'pair_mode': self.pair_mode,
            'pair_delta_ms': self.pair_delta_ms,
            'roi_xyxy_px': self.roi,
            'depth_display_range_m': [self.min_depth, self.max_depth],
            'rgb_file': str(rgb_path), 'depth_file': str(depth_path),
            'overlay_file': str(overlay_path),
            'servo_command_sent': False, 'camera_parameter_changed': False,
        }
        (self.output_dir / f'{stamp}_metadata.json').write_text(
            json.dumps(data, indent=2) + '\n')
        print(json.dumps(data, ensure_ascii=False, indent=2))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--output-dir', default='/ws/docs/真机/tmp/data/d435i_viewer')
    ap.add_argument('--min-depth-m', type=float, default=0.15)
    ap.add_argument('--max-depth-m', type=float, default=1.50)
    ap.add_argument('--color-topic', default='/camera/camera/color/image_raw')
    ap.add_argument('--depth-topic', default='/camera/camera/aligned_depth_to_color/image_raw')
    ap.add_argument('--roi', nargs=4, type=int, metavar=('X0', 'Y0', 'X1', 'Y1'),
                    help='initial tabletop ROI in native RGB pixels')
    args = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node('d435i_realtime_viewer')
    viewer = Viewer(Path(args.output_dir), args.min_depth_m, args.max_depth_m)
    if args.roi is not None:
        x0, y0, x1, y1 = args.roi
        viewer.roi = viewer.normalized_roi((x0, y0), (x1, y1))
    node.create_subscription(RosImage, args.color_topic, viewer.receive_rgb,
                             qos_profile_sensor_data)
    node.create_subscription(RosImage, args.depth_topic, viewer.receive_depth,
                             qos_profile_sensor_data)
    root = tk.Tk()
    root.title('D435i view adjustment')
    # Docker/X11 window managers may restore Tk windows minimized or off-screen.
    root.geometry('1200x700+0+0')
    root.minsize(640, 360)
    root.resizable(True, True)
    root.deiconify()
    root.state('normal')
    root.attributes('-topmost', True)
    root.lift()
    root.focus_force()
    status_label = tk.Label(root, text='等待RGB和深度帧...', anchor='w')
    status_label.pack(fill='x')
    image_label = tk.Label(root)
    image_label.pack(fill='both', expand=True)
    state = {'display_scale': 1.0, 'image_width': 0, 'image_height': 0}

    def to_original(x, y):
        scale = state['display_scale']
        return (max(0, min(viewer.rgb.shape[1] - 1, round(x / scale))),
                max(0, min(viewer.rgb.shape[0] - 1, round(y / scale))))

    def mouse_down(event):
        if viewer.rgb is not None:
            viewer.drag_start = to_original(event.x, event.y)
            viewer.dragging = True

    def mouse_move(event):
        if viewer.dragging and viewer.drag_start is not None:
            viewer.roi = viewer.normalized_roi(viewer.drag_start,
                                                to_original(event.x, event.y))

    def mouse_up(event):
        if viewer.dragging and viewer.drag_start is not None:
            viewer.roi = viewer.normalized_roi(viewer.drag_start,
                                                to_original(event.x, event.y))
        viewer.dragging = False
        viewer.drag_start = None

    image_label.bind('<ButtonPress-1>', mouse_down)
    image_label.bind('<B1-Motion>', mouse_move)
    image_label.bind('<ButtonRelease-1>', mouse_up)

    def update():
        if not rclpy.ok():
            root.destroy()
            return
        rclpy.spin_once(node, timeout_sec=0.001)
        frame = viewer.render()
        if frame is not None:
            status_label.configure(text=(
                f'RGB={viewer.rgb.shape[1]}x{viewer.rgb.shape[0]} '
                f' depth={viewer.depth_m.shape[1]}x{viewer.depth_m.shape[0]} '
                f' pair={viewer.pair_mode} dt={viewer.pair_delta_ms:.1f}ms '
                f' RGB_stamp={viewer.rgb_stamp}'))
            max_width, max_height = 1500, 760
            scale = min(1.0, max_width / frame.width, max_height / frame.height)
            shown = frame.resize((round(frame.width * scale),
                                  round(frame.height * scale)), Image.Resampling.BILINEAR)
            state['display_scale'] = scale
            state['image_width'], state['image_height'] = shown.size
            image_label.image = ImageTk.PhotoImage(shown)
            image_label.configure(image=image_label.image)
        else:
            status_label.configure(text=(
                f'等待帧: RGB={viewer.rgb is not None} '
                f'depth={viewer.depth_m is not None} '
                f'topics={args.color_topic} | {args.depth_topic}'))
        root.after(20, update)

    def key(event):
        if event.keysym.lower() == 'q' or event.keysym == 'Escape':
            root.destroy()
        elif event.keysym.lower() == 's':
            viewer.save()
        elif event.keysym.lower() == 'r':
            viewer.roi = None
        elif event.keysym.lower() == 'm':
            viewer.show_mask = not viewer.show_mask

    root.bind('<Key>', key)
    root.protocol('WM_DELETE_WINDOW', root.destroy)
    try:
        root.after(0, update)
        root.update_idletasks()
        root.deiconify()
        root.state('normal')
        root.lift()
        root.mainloop()
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
