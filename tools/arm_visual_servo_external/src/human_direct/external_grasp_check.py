#!/usr/bin/env python3
"""External RGB grasp check using a movable D435i-style camera, no extrinsics.

Works in image space only: red block fit, dark jaw candidates near the block,
jaw-face lines, block-in-opening test, and optional before/after held-vs-slip
check. No robot IO, no camera commands, no cv2 dependency.
"""
import argparse
import json
import math
import time
from pathlib import Path

import numpy as np
from PIL import Image as PILImage, ImageDraw

try:
    from capture_red_block_rgb import fit_min_area_rectangle, locate_red
except ImportError:  # pragma: no cover - direct execution from another cwd
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from capture_red_block_rgb import fit_min_area_rectangle, locate_red

DEFAULT_OUTPUT = Path('/ws/tools/arm_visual_servo_external/data/tmp')


def wrap90(value):
    return ((value + 45.0) % 90.0) - 45.0


def red_mask(rgb):
    r, g, b = (rgb[:, :, index].astype(np.int32) for index in range(3))
    return (r > 90) & (r * 100 > 135 * g) & (r * 100 > 135 * b) & (r - g > 25)


def dark_mask(rgb, threshold=85):
    r, g, b = (rgb[:, :, index].astype(np.int32) for index in range(3))
    luminance = (r * 299 + g * 587 + b * 114) // 1000
    return luminance < threshold


def components(mask):
    """4-connected components; returns list of (ys, xs) arrays."""
    height, width = mask.shape
    seen = np.zeros(mask.shape, dtype=bool)
    out = []
    for row, col in zip(*np.where(mask)):
        row, col = int(row), int(col)
        if seen[row, col]:
            continue
        stack = [(row, col)]
        seen[row, col] = True
        ys, xs = [], []
        while stack:
            y, x = stack.pop()
            ys.append(y)
            xs.append(x)
            for yy, xx in ((y-1, x), (y+1, x), (y, x-1), (y, x+1)):
                if 0 <= yy < height and 0 <= xx < width and mask[yy, xx] and not seen[yy, xx]:
                    seen[yy, xx] = True
                    stack.append((yy, xx))
        out.append((np.asarray(ys), np.asarray(xs)))
    return out


def pca_line(points):
    """Total-least-squares line: angle in image degrees, point, normal."""
    array = np.asarray(points, dtype=np.float64)
    centre = array.mean(axis=0)
    covariance = np.cov((array - centre).T)
    eigenvalues, eigenvectors = np.linalg.eigh(covariance)
    direction = eigenvectors[:, int(np.argmax(eigenvalues))]
    angle = math.degrees(math.atan2(direction[1], direction[0])) % 180.0
    normal = np.array([-direction[1], direction[0]])
    return {'angle_deg': float(angle), 'point_xy': [float(centre[0]), float(centre[1])],
            'normal_xy': [float(normal[0]), float(normal[1])],
            'elongation': float(math.sqrt(max(eigenvalues) / max(min(eigenvalues), 1e-9)))}


def robust_face_line(points):
    """Fit a line to jaw boundary points, trimming outliers twice."""
    line = pca_line(points)
    selected = np.asarray(points, dtype=np.float64)
    normal = np.asarray(line['normal_xy'])
    point = np.asarray(line['point_xy'])
    for _ in range(2):
        residuals = (selected - point) @ normal
        median = np.median(residuals)
        mad = np.median(np.abs(residuals - median))
        keep = np.abs(residuals - median) <= max(2.0, 2.5 * 1.4826 * mad)
        if keep.sum() < 8:
            break
        selected = selected[keep]
        line = pca_line(selected)
        normal = np.asarray(line['normal_xy'])
        point = np.asarray(line['point_xy'])
    line['boundary_points_used'] = int(len(selected))
    return line


def _scan_face(rgb, bbox, side, *, search_px=110, dark_threshold=80, run_px=3):
    """Scan outward from a block side for the first dark run = jaw inner face.

    Returns boundary points on the jaw face, or None when no consistent dark
    run is found. This is robust to dark arms/people connected to the jaw.
    """
    height, width = rgb.shape[:2]
    x0, y0, x1, y1 = bbox
    luminance = (rgb[:, :, 0].astype(np.int32) * 299
                 + rgb[:, :, 1].astype(np.int32) * 587
                 + rgb[:, :, 2].astype(np.int32) * 114) // 1000
    points = []
    ys = range(max(0, y0 + 4), min(height, y1 - 3))
    for y in ys:
        if side == 'left':
            for distance in range(2, min(search_px, x0) + 1):
                x = x0 - distance
                if x < run_px:
                    break
                if all(luminance[y, x - offset] < dark_threshold for offset in range(run_px)):
                    points.append((float(x), float(y)))
                    break
        else:
            for distance in range(2, min(search_px, width - 1 - x1) + 1):
                x = x1 + distance
                if x + run_px >= width:
                    break
                if all(luminance[y, x + offset] < dark_threshold for offset in range(run_px)):
                    points.append((float(x), float(y)))
                    break
    if len(points) < max(10, 0.25 * len(list(ys))):
        return None
    return robust_face_line(points)


def _jaw_from_scan(rgb, bbox, side, **kwargs):
    face = _scan_face(rgb, bbox, side, **kwargs)
    if face is None:
        return None
    xs = []
    ys = []
    anchor = face['point_xy']
    normal = face['normal_xy']
    direction = (-normal[1], normal[0])
    return {'side': side, 'face': face,
            'anchor_xy': anchor, 'direction_xy': direction}


def _signed_distance(point, line):
    point = np.asarray(point, dtype=np.float64)
    anchor = np.asarray(line['point_xy'])
    normal = np.asarray(line['normal_xy'])
    distance = float((point - anchor) @ normal)
    return distance if distance >= 0 else -distance


def _line_side_distances(corners, line):
    anchor = np.asarray(line['point_xy'], dtype=np.float64)
    normal = np.asarray(line['normal_xy'], dtype=np.float64)
    signed = [float((np.asarray(corner, dtype=np.float64) - anchor) @ normal)
              for corner in corners]
    if sum(1 for value in signed if value < 0) > len(signed) / 2:
        signed = [-value for value in signed]
        signed_normal = [-normal[0], -normal[1]]
        line = dict(line)
        line['normal_xy'] = [float(signed_normal[0]), float(signed_normal[1])]
    return signed, line


def analyze_frame(rgb, *, min_red_pixels=200, dark_threshold=85):
    if (not isinstance(rgb, np.ndarray) or rgb.dtype != np.uint8 or rgb.ndim != 3
            or rgb.shape[2] != 3):
        raise ValueError('uint8_RGB_image_required')
    height, width = rgb.shape[:2]
    red = locate_red(rgb, min_pixels=min_red_pixels)
    result = {'status': 'NO_RED_BLOCK', 'image_wh': [int(width), int(height)],
              'red': red, 'jaws': [], 'left_jaw': None, 'right_jaw': None,
              'partner_inferred': None, 'block_inside_opening': None,
              'parallel_error_deg': None, 'reasons': []}
    if not red.get('center_xy_px') or not red.get('fit_rectangle'):
        result['reasons'].append('red_block_not_detected')
        return result
    fit = red['fit_rectangle']
    cx, cy = red['center_xy_px']
    corners = fit['corners_xy_px']
    edge_angle = fit['angle_deg']
    half_short = min(fit['size_wh_px']) / 2.0
    x0, y0, x1, y1 = red['bounding_box_xyxy_inclusive_px']
    margin = max(x1 - x0, y1 - y0, 60)
    rx0, ry0 = max(0, int(x0 - margin)), max(0, int(y0 - margin))
    rx1, ry1 = min(width - 1, int(x1 + margin)), min(height - 1, int(y1 + margin))
    jaws = {}
    for side in ('left', 'right'):
        jaw = _jaw_from_scan(rgb, red['bounding_box_xyxy_inclusive_px'], side,
                             dark_threshold=dark_threshold)
        if jaw is None:
            continue
        face = jaw['face']
        signed, face = _line_side_distances(corners, face)
        gap_edge = min(signed)
        entry = {'side': side, 'pixels': None,
                 'centroid_xy': [round(value, 2) for value in jaw['anchor_xy']],
                 'bbox_xyxy': None,
                 'elongation': round(min(face.get('elongation', 0), 999.9), 2),
                 'face_angle_deg': round(face['angle_deg'], 2),
                 'face_point_xy': [round(value, 2) for value in face['point_xy']],
                 'face_normal_xy': [round(value, 4) for value in face['normal_xy']],
                 'block_center_to_face_px': round(_signed_distance([cx, cy], face), 2),
                 'block_edge_to_face_px': round(gap_edge, 2),
                 'boundary_points_used': face.get('boundary_points_used'),
                 'parallel_error_deg': round(wrap90(face['angle_deg'] - edge_angle), 2),
                 '_face': face}
        jaws[side] = entry
        result['jaws'].append(entry)
    result['left_jaw'] = jaws.get('left')
    result['right_jaw'] = jaws.get('right')
    if jaws:
        result['parallel_error_deg'] = max(abs(jaw['parallel_error_deg'])
                                           for jaw in jaws.values())
    if 'left' in jaws and 'right' in jaws:
        gaps = [jaws['left']['block_edge_to_face_px'],
                jaws['right']['block_edge_to_face_px']]
        result['block_inside_opening'] = all(gap >= -2.0 for gap in gaps)
        result['gaps_px'] = gaps
        if not result['block_inside_opening']:
            result['reasons'].append('block_outside_or_overlapping_jaw_face')
        if result['parallel_error_deg'] is not None and result['parallel_error_deg'] > 5.0:
            result['reasons'].append('jaw_block_not_parallel')
        result['status'] = 'BOTH_JAWS_VISIBLE'
    elif jaws:
        side = next(iter(jaws))
        visible = jaws[side]
        predicted = [2.0 * cx - visible['centroid_xy'][0],
                     2.0 * cy - visible['centroid_xy'][1]]
        inside = (0 <= predicted[0] < width and 0 <= predicted[1] < height)
        result['partner_inferred'] = {
            'side': 'right' if side == 'left' else 'left',
            'predicted_centroid_xy': [round(predicted[0], 2), round(predicted[1], 2)],
            'predicted_inside_image': bool(inside),
            'method': 'mirror_visible_jaw_across_block_centroid'}
        result['status'] = 'ONE_JAW_VISIBLE'
        result['reasons'].append('one_jaw_missing_or_occluded')
    else:
        result['status'] = 'NO_JAWS_NEAR_BLOCK'
        result['reasons'].append('no_dark_jaw_components_near_block')
    if red['status'] == 'HOLD':
        result['reasons'].extend(red.get('reasons') or [])
    return result


def _red_center(result):
    return (result.get('red') or {}).get('center_xy_px')


def _jaw_midpoint(result):
    left = result.get('left_jaw') or {}
    right = result.get('right_jaw') or {}
    if left and right:
        return [(left['centroid_xy'][0] + right['centroid_xy'][0]) / 2.0,
                (left['centroid_xy'][1] + right['centroid_xy'][1]) / 2.0]
    return None


def compare_frames(before, after, *, held_tolerance_px=10.0, move_threshold_px=5.0):
    b_red, a_red = _red_center(before), _red_center(after)
    b_mid, a_mid = _jaw_midpoint(before), _jaw_midpoint(after)
    out = {'status': 'INSUFFICIENT_DATA', 'grasp_confirmed': False,
           'slip_suspected': False, 'reasons': []}
    if not b_red or not a_red:
        out['reasons'].append('red_block_missing_in_one_frame')
        return out
    red_delta = [a_red[0] - b_red[0], a_red[1] - b_red[1]]
    out['red_delta_xy_px'] = [round(value, 2) for value in red_delta]
    out['red_move_px'] = round(math.hypot(*red_delta), 2)
    if b_mid and a_mid:
        jaw_delta = [a_mid[0] - b_mid[0], a_mid[1] - b_mid[1]]
        relative = [red_delta[0] - jaw_delta[0], red_delta[1] - jaw_delta[1]]
        out['jaw_mid_delta_xy_px'] = [round(value, 2) for value in jaw_delta]
        out['jaw_move_px'] = round(math.hypot(*jaw_delta), 2)
        out['relative_shift_px'] = round(math.hypot(*relative), 2)
        if out['relative_shift_px'] <= held_tolerance_px:
            out['status'] = 'GRASP_CONFIRMED'
            out['grasp_confirmed'] = True
            if out['jaw_move_px'] < move_threshold_px and out['red_move_px'] < move_threshold_px:
                out['reasons'].append('no_significant_motion_between_frames')
        elif out['jaw_move_px'] >= move_threshold_px and (
                out['red_move_px'] < 0.4 * out['jaw_move_px']):
            out['status'] = 'SLIP_SUSPECTED'
            out['slip_suspected'] = True
            out['reasons'].append('jaw_moved_but_block_stayed')
        else:
            out['status'] = 'RELATIVE_MOTION_SUSPECTED'
            out['reasons'].append('block_moved_differently_from_jaws')
    else:
        out['reasons'].append('two_jaws_not_visible_in_both_frames')
    return out


def _draw_line(draw, line, width, height, color, dash=False):
    point = np.asarray(line['point_xy'], dtype=np.float64)
    normal = np.asarray(line['normal_xy'], dtype=np.float64)
    direction = np.array([-normal[1], normal[0]])
    length = max(width, height) * 2
    a = point - direction * length
    b = point + direction * length
    if not dash:
        draw.line((a[0], a[1], b[0], b[1]), fill=color, width=2)
        return
    for index in range(0, 40):
        if index % 2:
            continue
        start = a + (b - a) * (index / 40.0)
        end = a + (b - a) * ((index + 1) / 40.0)
        draw.line((start[0], start[1], end[0], end[1]), fill=color, width=2)


def annotate(rgb, result):
    image = PILImage.fromarray(rgb)
    draw = ImageDraw.Draw(image)
    height, width = rgb.shape[:2]
    red = result.get('red') or {}
    fit = red.get('fit_rectangle')
    if fit:
        polygon = [tuple(point) for point in fit['corners_xy_px']]
        draw.line(polygon + [polygon[0]], fill='yellow', width=2)
        cx, cy = red['center_xy_px']
        draw.ellipse((cx - 4, cy - 4, cx + 4, cy + 4), outline='lime', width=2)
        draw.text((cx + 6, cy + 6), f'red ({cx:.1f},{cy:.1f})', fill='lime',
                  stroke_width=1, stroke_fill='black')
    colors = {'left': ('magenta', (255, 0, 255)), 'right': ('cyan', (0, 255, 255))}
    for jaw in result.get('jaws') or []:
        name, color = colors[jaw['side']]
        if jaw.get('bbox_xyxy'):
            x0, y0, x1, y1 = jaw['bbox_xyxy']
            draw.rectangle((x0, y0, x1, y1), outline=color, width=2)
        _draw_line(draw, jaw['_face'], width, height, color)
        px, py = jaw['centroid_xy']
        draw.text((px + 4, py + 4), f"{jaw['side'][0].upper()} jaw", fill=color,
                  stroke_width=1, stroke_fill='black')
    partner = result.get('partner_inferred')
    if partner:
        px, py = partner['predicted_centroid_xy']
        color = (255, 120, 0) if partner['predicted_inside_image'] else (160, 160, 160)
        draw.ellipse((px - 6, py - 6, px + 6, py + 6), outline=color, width=2)
        draw.line((px - 10, py, px + 10, py), fill=color, width=1)
        draw.text((px + 7, py - 14), 'pred', fill=color, stroke_width=1, stroke_fill='black')
    status = result.get('status', '?')
    text = f'{status}  parallel={result.get("parallel_error_deg")}  inside={result.get("block_inside_opening")}'
    draw.text((8, 8), text, fill='white', stroke_width=2, stroke_fill='black')
    return image


def _load_rgb(path):
    with PILImage.open(path) as image:
        return np.array(image.convert('RGB'))


def run_single(image_path, output_dir):
    rgb = _load_rgb(image_path)
    result = analyze_frame(rgb)
    output_dir.mkdir(parents=True, exist_ok=True)
    raw = output_dir / 'raw_rgb.png'
    PILImage.fromarray(rgb).save(raw)
    annotate(rgb, result).save(output_dir / 'annotated.png')
    payload = {'schema': 'external_grasp_check_v1', 'mode': 'single',
               'input_image': str(image_path), 'analysis': result}
    (output_dir / 'result.json').write_text(
        json.dumps(payload, indent=2, ensure_ascii=False, allow_nan=False) + '\n')
    return payload


def run_compare(before_path, after_path, output_dir):
    before_rgb = _load_rgb(before_path)
    after_rgb = _load_rgb(after_path)
    before = analyze_frame(before_rgb)
    after = analyze_frame(after_rgb)
    comparison = compare_frames(before, after)
    output_dir.mkdir(parents=True, exist_ok=True)
    PILImage.fromarray(before_rgb).save(output_dir / 'before_raw_rgb.png')
    PILImage.fromarray(after_rgb).save(output_dir / 'after_raw_rgb.png')
    annotate(before_rgb, before).save(output_dir / 'before_annotated.png')
    annotate(after_rgb, after).save(output_dir / 'after_annotated.png')
    payload = {'schema': 'external_grasp_check_v1', 'mode': 'compare',
               'before_image': str(before_path), 'after_image': str(after_path),
               'before': before, 'after': after, 'comparison': comparison}
    (output_dir / 'result.json').write_text(
        json.dumps(payload, indent=2, ensure_ascii=False, allow_nan=False) + '\n')
    return payload


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--image', help='single RGB frame')
    parser.add_argument('--before', help='RGB frame before lift')
    parser.add_argument('--after', help='RGB frame after lift')
    parser.add_argument('--output-dir', default=None)
    args = parser.parse_args()
    if args.image and not (args.before or args.after):
        target = Path(args.output_dir) if args.output_dir else (
            DEFAULT_OUTPUT / ('external_grasp_check_' + time.strftime('%Y%m%d_%H%M%S')))
        payload = run_single(Path(args.image), target)
        print(json.dumps({'output_dir': str(target), 'status': payload['analysis']['status'],
                          'parallel_error_deg': payload['analysis'].get('parallel_error_deg'),
                          'block_inside_opening': payload['analysis'].get('block_inside_opening')},
                         ensure_ascii=False))
        return 0
    if args.before and args.after:
        target = Path(args.output_dir) if args.output_dir else (
            DEFAULT_OUTPUT / ('external_grasp_compare_' + time.strftime('%Y%m%d_%H%M%S')))
        payload = run_compare(Path(args.before), Path(args.after), target)
        print(json.dumps({'output_dir': str(target), 'comparison': payload['comparison']},
                         ensure_ascii=False))
        return 0
    parser.error('use --image OR --before with --after')


if __name__ == '__main__':
    raise SystemExit(main())
