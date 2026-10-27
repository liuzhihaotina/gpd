#!/usr/bin/env python3
"""Read one existing ROS2 RGB frame; locate largest red component, no robot IO.

Run inside configured ROS2 environment (ROS_DOMAIN_ID=100); never launches
camera/arm drivers, SSH, Docker, SDK, serial, or any servo node. --input-image
provides offline replay. Red silhouette centroid and four axis-aligned yellow
bounding-box corners are image-coordinate proxies, NOT physical block corners
or grasp/contact geometry. Two bottom dark blobs are labeled left/right
candidates only; their centroids are NOT verified fingertip contact points.
"""
import argparse
import hashlib
import io
import json
import math
import os
from pathlib import Path
import tempfile
import time

import numpy as np
from PIL import Image as PILImage, ImageDraw

TOPIC = '/depth_cam/rgb/image_raw'
DEFAULT_DATA = Path('/ws/tools/arm_visual_servo_external/data/tmp')
OUTPUT_NAMES = ('raw_rgb.png', 'annotated.png', 'result.json')
MAX_IMAGE_BYTES = 16 * 1024 * 1024


def decode_ros_rgb(message):
    """Decode rgb8/bgr8 including padded rows; reject truncated payloads."""
    width, height, step = message.width, message.height, message.step
    if (type(width) is not int or type(height) is not int or type(step) is not int
            or not 0 < width <= 4096 or not 0 < height <= 4096
            or step < width * 3 or step * height > MAX_IMAGE_BYTES
            or message.encoding not in ('rgb8', 'bgr8')):
        raise ValueError('unsupported_rgb8_bgr8_image_shape_or_encoding')
    raw = memoryview(message.data).cast('B')
    if len(raw) != step * height:
        raise ValueError('rgb_data_length_mismatch')
    rgb = np.ndarray((height, width, 3), dtype=np.uint8, buffer=raw,
                     strides=(step, 3, 1)).copy()
    if message.encoding == 'bgr8':
        rgb = rgb[:, :, ::-1].copy()
    return rgb


def _header_age_s(message, received_wall):
    """Check source ROS timestamp against wall clock; receipt time alone is not freshness."""
    stamp = message.header.stamp
    if (type(stamp.sec) is not int or type(stamp.nanosec) is not int
            or stamp.sec <= 0 or not 0 <= stamp.nanosec < 1_000_000_000):
        raise ValueError('rgb_header_stamp_invalid')
    age = received_wall - (stamp.sec + stamp.nanosec * 1e-9)
    if not 0 <= age <= 2.0:
        raise ValueError('rgb_header_stale_future_or_clock_mismatch')
    return age


def capture_one(topic=TOPIC, timeout_s=10.0):
    """Subscribe once to existing ROS topic. Header stamp is NOT monotonic."""
    if os.environ.get('ROS_DOMAIN_ID') != '100':
        raise RuntimeError('ROS_DOMAIN_ID_100_required_for_existing_camera')
    if not 0 < timeout_s <= 30:
        raise ValueError('timeout_must_be_0_to_30_s')
    # Lazy imports: offline replay and module import never initialize ROS.
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image as ROSImage

    received = []
    rclpy.init()
    node = None
    try:
        node = rclpy.create_node('human_direct_red_block_rgb_readonly')

        def on_image(message):
            if not received:
                received.append((message, time.monotonic(), time.time()))

        node.create_subscription(ROSImage, topic, on_image, qos_profile_sensor_data)
        deadline = time.monotonic() + timeout_s
        while not received and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=min(0.1, max(0., deadline-time.monotonic())))
        if not received:
            raise TimeoutError('rgb_topic_timeout_no_frame')
        message, receipt, wall_received = received[0]
        rgb = decode_ros_rgb(message)
        age = _header_age_s(message, wall_received)
        return rgb, {
            'source': 'existing_ros_image_subscription', 'topic': topic,
            'ros_header_frame_id': message.header.frame_id,
            'ros_header_stamp_sec_nanosec': [message.header.stamp.sec,
                                             message.header.stamp.nanosec],
            'ros_encoding': message.encoding, 'received_monotonic': receipt,
            'ros_header_age_at_receipt_s': age,
            'captured_monotonic': None,
            'capture_clock_verified': False,
            'hardware_position_measured': False,
        }
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


def _convex_hull(points):
    """Andrew monotone chain; returns hull vertices in counter-clockwise order."""
    pts = sorted({(round(float(x), 6), round(float(y), 6)) for x, y in points})
    if len(pts) <= 2:
        return np.asarray(pts, dtype=np.float64).reshape(-1, 2)

    def cross(o, a, b):
        return (a[0]-o[0])*(b[1]-o[1]) - (a[1]-o[1])*(b[0]-o[0])

    lower = []
    for point in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], point) <= 0:
            lower.pop()
        lower.append(point)
    upper = []
    for point in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], point) <= 0:
            upper.pop()
        upper.append(point)
    return np.asarray(lower[:-1] + upper[:-1], dtype=np.float64)


def fit_min_area_rectangle(xs, ys):
    """Minimum-area rotated rectangle of pixel set; image x-right y-down degrees."""
    hull = _convex_hull(np.c_[np.asarray(xs), np.asarray(ys)])
    if len(hull) == 0:
        raise ValueError('nonempty_pixel_points_required')
    if len(hull) == 1:
        x, y = float(hull[0][0]), float(hull[0][1])
        return {'center_xy_px': [x, y], 'size_wh_px': [1.0, 1.0],
                'angle_deg': 0.0, 'corners_xy_px': [[x, y]]*4, 'area_px': 0.0}
    best = None
    for index in range(len(hull)):
        first, second = hull[index], hull[(index+1) % len(hull)]
        theta = math.atan2(second[1]-first[1], second[0]-first[0])
        cos_t, sin_t = math.cos(theta), math.sin(theta)
        xr = cos_t*hull[:, 0] + sin_t*hull[:, 1]
        yr = -sin_t*hull[:, 0] + cos_t*hull[:, 1]
        x0, x1 = float(xr.min()), float(xr.max())
        y0, y1 = float(yr.min()), float(yr.max())
        width, height = x1-x0, y1-y0
        area = width*height
        if best is None or area < best[0] - 1e-9:
            best = (area, theta, width, height, x0, x1, y0, y1)
    area, theta, width, height, x0, x1, y0, y1 = best
    cos_t, sin_t = math.cos(theta), math.sin(theta)
    def to_image(xr, yr):
        return [cos_t*xr - sin_t*yr, sin_t*xr + cos_t*yr]
    corners = [to_image(x0, y0), to_image(x1, y0),
               to_image(x1, y1), to_image(x0, y1)]
    angle = math.degrees(theta) % 180.0
    size = [width, height]
    if height > width:
        angle = (angle + 90.0) % 180.0
        size = [height, width]
    center = [sum(point[0] for point in corners)/4.0,
              sum(point[1] for point in corners)/4.0]
    return {'center_xy_px': center, 'size_wh_px': size, 'angle_deg': angle,
            'corners_xy_px': corners, 'area_px': area}


def locate_red(rgb, *, min_pixels=200):
    """Largest 4-connected red region; inclusive pixel coordinates (0,0 top-left)."""
    if (not isinstance(rgb, np.ndarray) or rgb.dtype != np.uint8 or rgb.ndim != 3
            or rgb.shape[2] != 3 or type(min_pixels) is not int or min_pixels < 1):
        raise ValueError('uint8_RGB_array_and_positive_min_pixels_required')
    height, width = rgb.shape[:2]
    r, g, b = (rgb[:, :, c].astype(np.int32) for c in range(3))
    mask = (r > 90) & (r * 100 > 135 * g) & (r * 100 > 135 * b) & (r-g > 25)
    seen = np.zeros(mask.shape, dtype=bool)
    groups = []
    for row, col in zip(*np.where(mask)):
        if seen[row, col]:
            continue
        stack = [(int(row), int(col))]
        seen[row, col] = True
        group = []
        while stack:
            y, x = stack.pop()
            group.append((y, x))
            for yy, xx in ((y-1, x), (y+1, x), (y, x-1), (y, x+1)):
                if (0 <= yy < height and 0 <= xx < width
                        and mask[yy, xx] and not seen[yy, xx]):
                    seen[yy, xx] = True
                    stack.append((yy, xx))
        groups.append(group)
    groups.sort(key=len, reverse=True)
    reasons = []
    if not groups or len(groups[0]) < min_pixels:
        reasons.append('red_block_not_found')
        return {'status': 'HOLD', 'reasons': reasons, 'center_xy_px': None,
                'bounding_box_corners_xy_px': None, 'pixels': len(groups[0]) if groups else 0}
    if len(groups) > 1 and len(groups[1]) >= max(min_pixels, len(groups[0]) * .5):
        reasons.append('multiple_large_red_regions')
    pixels = np.asarray(groups[0], dtype=np.int32)
    ys, xs = pixels[:, 0], pixels[:, 1]
    xmin, xmax, ymin, ymax = int(xs.min()), int(xs.max()), int(ys.min()), int(ys.max())
    cx, cy = float(xs.mean()), float(ys.mean())
    dxs = xs.astype(np.float64) - cx
    dys = ys.astype(np.float64) - cy
    mu20, mu02, mu11 = (dxs*dxs).mean(), (dys*dys).mean(), (dxs*dys).mean()
    theta = 0.5 * np.degrees(np.arctan2(2*mu11, mu20-mu02))
    fit_rect = fit_min_area_rectangle(xs, ys)
    if xmin <= 2 or ymin <= 2 or xmax >= width-3 or ymax >= height-3:
        reasons.append('red_region_clipped_by_image_border')

    return {
        'status': 'HOLD' if reasons else 'DETECTED_PROXY_ONLY',
        'reasons': reasons, 'pixels': len(groups[0]),
        'center_xy_px': [cx, cy],
        'center_definition': 'red_silhouette_pixel_centroid_not_grasp_center',
        'orientation_deg': round(float(theta), 2),
        'orientation_definition': 'second_moment_axis_degrees_image_x_right_y_down',
        'bounding_box_xyxy_inclusive_px': [xmin, ymin, xmax, ymax],
        'bounding_box_corners_xy_px': {
            'top_left': [xmin, ymin], 'top_right': [xmax, ymin],
            'bottom_right': [xmax, ymax], 'bottom_left': [xmin, ymax],
        },
        'bounding_box_corners_are_physical_block_corners': False,
        'fit_rectangle': {
            'center_xy_px': [round(v, 2) for v in fit_rect['center_xy_px']],
            'size_wh_px': [round(v, 2) for v in fit_rect['size_wh_px']],
            'angle_deg': round(fit_rect['angle_deg'], 2),
            'corners_xy_px': [[round(v, 2) for v in point]
                              for point in fit_rect['corners_xy_px']],
            'area_px': round(fit_rect['area_px'], 2),
            'definition': 'minimum_area_rotated_rectangle_of_red_component_pixel_centers',
            'corners_are_physical_block_corners': False,
        },
    }


def locate_gripper_tip_candidates(rgb, *, min_pixels=80, bottom_fraction=.78,
                                  tip_left_x=200.0, tip_right_x=575.0):
    """Find two bottom dark blobs, label left/right by image x; proxy only.

    Identical threshold/ROI semantics to gripper_observation.detect_gripper,
    but self-contained so human_direct script also runs standalone. Blob
    centroids are NOT finger tips or verified contact points; clipped blobs
    remain diagnostic candidates with explicit incomplete-visibility flag.
    """
    if (not isinstance(rgb, np.ndarray) or rgb.dtype != np.uint8 or rgb.ndim != 3
            or rgb.shape[2] != 3 or type(min_pixels) is not int or min_pixels < 1
            or not isinstance(bottom_fraction,(int,float))
            or not .4 <= bottom_fraction < .9):
        raise ValueError('uint8_RGB_and_bounded_dark_blob_thresholds_required')
    height, width = rgb.shape[:2]
    pixels = rgb.astype(np.int32)
    mask = ((pixels.sum(axis=2) < 3*68)
            & ((pixels.max(axis=2) - pixels.min(axis=2)) < 58))
    mask[:int(height*bottom_fraction)] = False
    seen = np.zeros(mask.shape, dtype=bool)
    components = []
    for row, col in zip(*np.where(mask)):
        if seen[row, col]:
            continue
        seen[row, col] = True
        stack = [(int(row), int(col))]
        group = []
        while stack:
            y, x = stack.pop()
            group.append((y, x))
            for yy, xx in ((y-1, x), (y+1, x), (y, x-1), (y, x+1)):
                if (0 <= yy < height and 0 <= xx < width
                        and mask[yy, xx] and not seen[yy, xx]):
                    seen[yy, xx] = True
                    stack.append((yy, xx))
        if len(group) < min_pixels:
            continue
        points = np.asarray(group, dtype=np.int32)
        ys, xs = points[:, 0], points[:, 1]
        xmin, xmax = int(xs.min()), int(xs.max())
        ymin, ymax = int(ys.min()), int(ys.max())
        components.append({
            'center_xy_px': [float(xs.mean()), float(ys.mean())],
            'bounding_box_xyxy_inclusive_px': [xmin, ymin, xmax, ymax],
            'pixels': len(group),
            'touches_image_border': (xmin <= 2 or ymin <= 2
                                     or xmax >= width-3 or ymax >= height-3),
        })
    components.sort(key=lambda item: item['pixels'], reverse=True)
    all_components = list(components)
    rejected = []
    # Gripper jaws are the blobs cut by the bottom edge. Shadows/paper edges
    # higher in the frame must not be promoted to gripper candidates.
    bottom_edge_y = int(round(0.88 * height))
    components = [item for item in all_components
                  if item['bounding_box_xyxy_inclusive_px'][3] >= bottom_edge_y]
    selection = 'exactly_two'
    if len(components) > 2 and tip_left_x is not None and tip_right_x is not None:
        # Pick the pair closest to the operator-provided fingertip X anchors.
        scale = width / 640.0
        anchor_l, anchor_r = tip_left_x * scale, tip_right_x * scale
        best = None
        for i in range(len(components)):
            for j in range(i + 1, len(components)):
                a, b = sorted((components[i], components[j]),
                              key=lambda item: item['center_xy_px'][0])
                score = (abs(a['center_xy_px'][0] - anchor_l)
                         + abs(b['center_xy_px'][0] - anchor_r))
                if best is None or score < best[0]:
                    best = (score, a, b)
        if best is not None:
            chosen = {id(best[1]), id(best[2])}
            rejected = [c for c in components if id(c) not in chosen]
            components = [best[1], best[2]]
            selection = 'expected_tip_anchors'
    reasons = []
    if len(components) < 2:
        reasons.append('fewer_than_two_bottom_dark_blobs')
    elif len(components) > 2:
        reasons.append('ambiguous_bottom_dark_blobs')
    left = right = None
    if len(components) == 2:
        left, right = sorted(components, key=lambda item: item['center_xy_px'][0])
        if right['center_xy_px'][0]-left['center_xy_px'][0] < .1*width:
            reasons.append('bottom_dark_blobs_not_separated')
        if abs(right['center_xy_px'][1]-left['center_xy_px'][1]) > .2*height:
            reasons.append('bottom_dark_blobs_height_mismatch')
    separation = None
    if left is not None and right is not None:
        separation = round(float(np.hypot(right['center_xy_px'][0]-left['center_xy_px'][0],
                                         right['center_xy_px'][1]-left['center_xy_px'][1])), 2)
    pair_visible = left is not None and right is not None and not reasons
    clipped = pair_visible and (left['touches_image_border'] or right['touches_image_border'])
    if clipped:
        reasons.append('tip_candidates_clipped_at_image_border')
    return {
        'status': ('TWO_TIP_CANDIDATES_CLIPPED' if clipped else
                   'TWO_TIP_CANDIDATES_ONLY' if pair_visible else 'HOLD'),
        'reasons': reasons,
        'left': left if pair_visible else None,
        'right': right if pair_visible else None,
        'tip_separation_px': separation,
        'candidate_count': len(components),
        'candidate_components': components,
        'ignored_non_bottom_components': [item for item in all_components
                                          if item not in components and item not in rejected],
        'rejected_extra_bottom_components': rejected,
        'selection_method': selection,
        'tip_anchors_x_px': [tip_left_x, tip_right_x],
        'pair_visible': pair_visible,
        'complete_visible': pair_visible and not clipped,
        'definition': 'bottom_dark_blobs_labeled_left_right_by_image_x',
        'confirmed_gripper_fingertips': False,
        'contact_points_verified': False,
    }


def _replace_outputs(output_dir, payloads):
    """Stage all files, then replace names atomically one by one; JSON last.

    The three-file set is not a single atomic transaction. Readers should
    check raw_rgb_sha256 in result.json when consuming a capture.
    """
    staged = {}
    try:
        for name in OUTPUT_NAMES:
            target = output_dir / name
            if target.is_symlink():
                raise ValueError('output_file_symlink_refused:' + name)
            fd, temp = tempfile.mkstemp(prefix='.capture-', dir=output_dir)
            staged[name] = temp
            with os.fdopen(fd, 'wb') as stream:
                stream.write(payloads[name])
                stream.flush()
                os.fsync(stream.fileno())
        for name in OUTPUT_NAMES:
            os.replace(staged[name], output_dir / name)
            del staged[name]
        directory_fd = os.open(output_dir, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(directory_fd)
        finally:
            os.close(directory_fd)
    finally:
        for temp in staged.values():
            os.unlink(temp)


def _axis_step(length):
    """Choose readable major spacing in pixels; return a smaller minor step."""
    major = 100 if length >= 400 else 50 if length >= 180 else 20 if length >= 80 else 10
    return major, max(1, major // 4)


def draw_pixel_axes(draw, width, height):
    """Draw full-width/top and full-height/left image rulers, inclusive ends."""
    x_end, y_end = width - 1, height - 1
    x_major, x_minor = _axis_step(width)
    y_major, y_minor = _axis_step(height)
    # Pixel (0,0) is actual origin. White on black stays legible on scene.
    for color, thickness in (('black', 5), ('white', 2)):
        draw.line(((0, 0), (x_end, 0)), fill=color, width=thickness)
        draw.line(((0, 0), (0, y_end)), fill=color, width=thickness)
    for x in range(x_minor, width, x_minor):
        major = x % x_major == 0
        size = 12 if major else 6
        draw.line(((x, 0), (x, min(y_end, size))), fill='black', width=4)
        draw.line(((x, 0), (x, min(y_end, size))), fill='white', width=2)
        if major and x < x_end - 35 and height >= 32:
            draw.text((max(15, x-9), 14), str(x), fill='white',
                      stroke_width=2, stroke_fill='black')
    for y in range(y_minor, height, y_minor):
        major = y % y_major == 0
        size = 12 if major else 6
        draw.line(((0, y), (min(x_end, size), y)), fill='black', width=4)
        draw.line(((0, y), (min(x_end, size), y)), fill='white', width=2)
        if major and y < y_end - 20 and width >= 50:
            draw.text((16, max(18, y-6)), str(y), fill='white',
                      stroke_width=2, stroke_fill='black')
    if width >= 130 and height >= 65:
        draw.text((15, 32), '(0,0) px', fill='white',
                  stroke_width=2, stroke_fill='black')
        draw.text((max(15, width-104), 33), f'x={x_end} W={width}',
                  fill='white', stroke_width=2, stroke_fill='black')
        draw.text((18, max(18, height-20)), f'y={y_end} H={height}',
                  fill='white', stroke_width=2, stroke_fill='black')
    return {'origin_xy_px': [0, 0], 'x_end_xy_px': [x_end, 0],
            'y_end_xy_px': [0, y_end], 'width_height_px': [width, height],
            'x_major_tick_interval_px': x_major,
            'y_major_tick_interval_px': y_major,
            'unit': 'image_pixels'}


def _clamp_text_xy(draw, width, height, x, y, text, *, line_height=12):
    """Return a top-left that keeps the text inside the image."""
    text_width = int(draw.textlength(text))
    x = max(2, min(int(x), max(2, width - text_width - 2)))
    y = max(2, min(int(y), max(2, height - line_height)))
    return x, y


def _legend_lines(width, height, observation, gripper):
    lines = ['image %dx%d px  origin (0,0) top-left' % (width, height),
             'RGB (not geometry)']
    if observation and observation.get('center_xy_px'):
        cx, cy = observation['center_xy_px']
        lines.append('red %s px=%s' % (observation.get('status'),
                                       observation.get('pixels')))
        lines.append('red center=(%.1f,%.1f)' % (cx, cy))
        corners = observation.get('bounding_box_corners_xy_px') or {}
        abbreviations = {'top_left': 'TL', 'top_right': 'TR',
                         'bottom_right': 'BR', 'bottom_left': 'BL'}
        parts = []
        for name in ('top_left', 'top_right', 'bottom_right', 'bottom_left'):
            point = corners.get(name)
            if point:
                parts.append('%s(%d,%d)' % (abbreviations[name], point[0], point[1]))
        fit = observation.get('fit_rectangle') or {}
        if fit.get('size_wh_px') and fit.get('angle_deg') is not None:
            lines.append('fit %.1fx%.1f px @ %.1f deg' % (
                fit['size_wh_px'][0], fit['size_wh_px'][1], fit['angle_deg']))
        if parts:
            lines.append('corners ' + ' '.join(parts))
    else:
        lines.append('red status=%s' % ((observation or {}).get('status'),))
    tips = gripper or {}
    lines.append('tips %s' % tips.get('status'))
    reasons = tips.get('reasons') or []
    if reasons:
        lines.append('tips reason=%s' % ','.join(reasons))
    components = tips.get('candidate_components') or []
    if components:
        lines.append('candidates=%d' % len(components))
        coords = []
        for index, component in enumerate(components):
            point = component.get('center_xy_px')
            if point:
                coords.append('C%d(%.0f,%.0f)' % (index + 1, point[0], point[1]))
        if coords:
            lines.append(' '.join(coords))
    tip_parts = []
    for side in ('left', 'right'):
        blob = tips.get(side)
        if blob and blob.get('center_xy_px'):
            x, y = blob['center_xy_px']
            tip_parts.append('%s tip=(%.1f,%.1f)' % (side.upper(), x, y))
        else:
            tip_parts.append('%s tip=none' % side.upper())
    lines.append(' | '.join(tip_parts))
    return lines


def run(output_dir=DEFAULT_DATA, *, input_image=None, topic=TOPIC, timeout_s=10.0, min_pixels=200,
        tip_left_x=200.0, tip_right_x=575.0):
    """Replace three named outputs after capture/analysis; no robot motion."""
    output_dir = Path(output_dir)
    if not output_dir.parent.is_dir():
        raise ValueError('output_parent_unavailable_no_implicit_mount')
    output_dir.mkdir(mode=0o700, exist_ok=True)
    if output_dir.is_symlink() or not output_dir.is_dir():
        raise ValueError('output_directory_must_not_be_symlink')
    if input_image is None:
        rgb, provenance = capture_one(topic, timeout_s)
    else:
        with PILImage.open(input_image) as image:
            rgb = np.array(image.convert('RGB'))
        provenance = {'source': 'offline_input_image', 'source_path': str(input_image),
                      'captured_monotonic': None, 'capture_clock_verified': False,
                      'hardware_position_measured': False}
    if rgb.nbytes > MAX_IMAGE_BYTES:
        raise ValueError('rgb_image_oversized')
    # Refuse symlink targets BEFORE writing any named output. Existing regular
    # files are intentionally replaced; paths outside output_dir are untouched.
    if any((output_dir / name).is_symlink() for name in OUTPUT_NAMES):
        raise ValueError('output_file_symlink_refused')
    raw_path = output_dir/'raw_rgb.png'
    raw_buffer = io.BytesIO()
    PILImage.fromarray(rgb).save(raw_buffer, format='PNG')
    raw_bytes = raw_buffer.getvalue()
    observation = locate_red(rgb, min_pixels=min_pixels)
    gripper = locate_gripper_tip_candidates(
        rgb, tip_left_x=tip_left_x, tip_right_x=tip_right_x)
    annotation = PILImage.fromarray(rgb)
    draw = ImageDraw.Draw(annotation)
    axes = draw_pixel_axes(draw, rgb.shape[1], rgb.shape[0])
    legend = _legend_lines(rgb.shape[1], rgb.shape[0], observation, gripper)
    fit_rect = observation.get('fit_rectangle')
    if fit_rect:
        polygon = [tuple(point) for point in fit_rect['corners_xy_px']]
        draw.line(polygon + [polygon[0]], fill='yellow', width=2)
        cx, cy = observation['center_xy_px']
        draw.ellipse((cx-4, cy-4, cx+4, cy+4), outline='lime', width=2)
        label = 'red (%.1f,%.1f)' % (cx, cy)
        draw.text(_clamp_text_xy(draw, rgb.shape[1], rgb.shape[0], cx + 6, cy + 6, label),
                  label, fill='lime', stroke_width=1, stroke_fill='black')
    # Only the two bottom-edge blobs are gripper candidates.
    for side, color in (('left', 'magenta'), ('right', 'cyan')):
        blob = gripper[side]
        if blob is None:
            continue
        x0, y0, x1, y1 = blob['bounding_box_xyxy_inclusive_px']
        draw.rectangle((x0, y0, x1, y1), outline=color, width=3)
        x, y = blob['center_xy_px']
        draw.ellipse((x-5, y-5, x+5, y+5), outline=color, width=2)
        draw.line(((x-8, y), (x+8, y)), fill=color, width=1)
        draw.line(((x, y-8), (x, y+8)), fill=color, width=1)
    annotated_buffer = io.BytesIO()
    annotation.save(annotated_buffer, format='PNG')
    result = {'schema': 'human-direct-red-block-rgb-v1',
              'annotation_legend': legend,
              'image_width_px': int(rgb.shape[1]), 'image_height_px': int(rgb.shape[0]),
              'coordinate_convention': 'x_right_y_down_origin_top_left_zero_based',
              'axes_drawn_on_annotated_image': True,
              'axes_are_image_pixels_not_camera_or_world_coordinates': True,
              'pixel_axes': axes,
              'raw_rgb_sha256': hashlib.sha256(raw_bytes).hexdigest(),
              'raw_rgb_path': str(raw_path),
              'annotated_path': str(output_dir/'annotated.png'),
              'provenance': provenance, 'detection': observation,
              'gripper_tip_candidates': gripper,
              'motion_sent': False, 'hardware_queries': 0,
              'servo_command_sent': False, 'grasp_center_verified': False,
              'clearance_verified': False}
    payloads = {'raw_rgb.png': raw_bytes,
                'annotated.png': annotated_buffer.getvalue(),
                'result.json': (json.dumps(result, indent=2, ensure_ascii=False,
                                           allow_nan=False)+'\n').encode('utf-8')}
    _replace_outputs(output_dir, payloads)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', default=DEFAULT_DATA, type=Path,
                        help='default: /ws/tools/arm_visual_servo_external/data/tmp; overwrites named outputs')
    parser.add_argument('--input-image', type=Path, help='offline test only; no ROS subscription')
    parser.add_argument('--topic', default=TOPIC, help='existing ROS2 RGB topic; live mode only')
    parser.add_argument('--timeout', type=float, default=10., help='ROS frame wait, max 30 s')
    parser.add_argument('--min-pixels', type=int, default=200)
    parser.add_argument('--tip-left-x', type=float, default=200.0,
                        help='expected left fingertip image x (anchor)')
    parser.add_argument('--tip-right-x', type=float, default=575.0,
                        help='expected right fingertip image x (anchor)')
    args = parser.parse_args()
    try:
        result = run(args.output_dir, input_image=args.input_image,
                 tip_left_x=args.tip_left_x, tip_right_x=args.tip_right_x,
                     topic=args.topic, timeout_s=args.timeout, min_pixels=args.min_pixels)
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return 0 if (result['detection']['status'] == 'DETECTED_PROXY_ONLY'
                     and result['gripper_tip_candidates']['pair_visible']) else 2
    except (OSError, ValueError, RuntimeError, TimeoutError, ImportError) as exc:
        print(json.dumps({'status': 'HOLD', 'reason': type(exc).__name__+':'+str(exc),
                          'motion_sent': False, 'hardware_queries': 0}, ensure_ascii=False))
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
