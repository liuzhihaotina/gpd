#!/usr/bin/env python3
"""Capture one raw Aurora 930 point cloud from the arm's existing ROS graph and
build a self-contained interactive WebGL viewer locally.

Read-only: no servo command, no IK, no GPD, no PCL/Open3D filter, no driver
parameter change. The arm-side helper only subscribes to already-published
topics (/depth_cam/depth_registered/points, /depth_cam/rgb/image_raw,
/depth_cam/rgb/camera_info) plus /tf_static, and writes an NPZ to /tmp.

Colors come from reprojecting each cloud point into the RGB image using the
static depth->rgb extrinsic and the RGB intrinsics. Points that fall outside the
RGB frame keep a neutral gray and are flagged in the metadata, never recolored
with a guess.

Display frame (viewer only): X forward, Y left, Z up, derived from the depth
optical frame by (x,y,z) -> (z,-x,-y). Raw optical coordinates are preserved in
the NPZ/CSV files.
"""
from __future__ import annotations

import argparse
import base64
import hashlib
import io
import json
import os
import shlex
import subprocess
import tarfile
from datetime import datetime
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
from render_d435i_raw_cloud import HTML, b64  # noqa: E402  (shared viewer template)


REMOTE_SAMPLER = r'''#!/usr/bin/env python3
"""Arm-side sampler: one raw cloud + RGB frame + intrinsics + static extrinsic.
Subscribe only. No publisher, no service call, no parameter write."""
import json
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from tf2_msgs.msg import TFMessage

OUT = sys.argv[1]
TIMEOUT = float(sys.argv[2]) if len(sys.argv) > 2 else 40.0


def stamp_ns(msg):
    return int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)


def cloud_xyz(msg):
    names = [f.name for f in msg.fields]
    for want in ('x', 'y', 'z'):
        if want not in names:
            raise ValueError('cloud missing field ' + want)
    offs = {f.name: f.offset for f in msg.fields}
    dtypes = {f.name: f.datatype for f in msg.fields}
    for want in ('x', 'y', 'z'):
        if dtypes[want] != 7:
            raise ValueError('cloud field %s is not float32' % want)
    n = msg.width * msg.height
    buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    buf = buf[: n * msg.point_step].reshape(n, msg.point_step)
    cols = []
    for want in ('x', 'y', 'z'):
        o = offs[want]
        cols.append(buf[:, o:o + 4].copy().view(np.float32).reshape(n))
    return np.column_stack(cols).astype(np.float32)


def image_bgr_or_rgb(msg):
    if msg.encoding not in ('rgb8', 'bgr8'):
        raise ValueError('unsupported color encoding: ' + msg.encoding)
    arr = np.ndarray((msg.height, msg.width, 3), np.uint8,
                     buffer=bytes(msg.data), strides=(msg.step, 3, 1)).copy()
    return arr[:, :, ::-1] if msg.encoding == 'bgr8' else arr


def quat_to_R(x, y, z, w):
    n = (x * x + y * y + z * z + w * w) ** 0.5
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


def main():
    rclpy.init()
    node = Node('sample_aurora_raw_cloud')
    box = {}
    tfs = {}

    def cloud_cb(msg):
        box.setdefault('cloud', msg)

    def rgb_cb(msg):
        box['rgb'] = msg

    def info_cb(msg):
        box['info'] = msg

    def tf_cb(msg):
        for t in msg.transforms:
            tfs[(t.header.frame_id, t.child_frame_id)] = t

    latched = QoSProfile(depth=10)
    latched.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
    latched.reliability = QoSReliabilityPolicy.RELIABLE

    node.create_subscription(PointCloud2, '/depth_cam/depth_registered/points', cloud_cb, qos_profile_sensor_data)
    node.create_subscription(Image, '/depth_cam/rgb/image_raw', rgb_cb, qos_profile_sensor_data)
    node.create_subscription(CameraInfo, '/depth_cam/rgb/camera_info', info_cb, qos_profile_sensor_data)
    node.create_subscription(TFMessage, '/tf_static', tf_cb, latched)

    deadline = time.monotonic() + TIMEOUT
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        if {'cloud', 'rgb', 'info'} <= set(box) and tfs:
            break
    node.destroy_node()
    rclpy.shutdown()
    missing = [k for k in ('cloud', 'rgb', 'info') if k not in box]
    if missing:
        raise SystemExit('missing topics within timeout: ' + ','.join(missing))

    cloud_msg, rgb_msg, info_msg = box['cloud'], box['rgb'], box['info']
    xyz = cloud_xyz(cloud_msg)
    rgb_img = image_bgr_or_rgb(rgb_msg)

    tf_keys = sorted('%s->%s' % k for k in tfs)
    pair = (rgb_msg.header.frame_id, cloud_msg.header.frame_id)
    inv = False
    t = tfs.get(pair)
    if t is None:
        t = tfs.get((pair[1], pair[0]))
        inv = t is not None
    if t is None:
        R = np.eye(3)
        p = np.zeros(3)
        src = 'identity-fallback'
    else:
        q = t.transform.rotation
        v = t.transform.translation
        R = quat_to_R(q.x, q.y, q.z, q.w)
        p = np.array([v.x, v.y, v.z], dtype=np.float64)
        if inv:
            R = R.T
            p = -R @ p
        src = ('inverted ' if inv else '') + '%s->%s' % (t.header.frame_id, t.child_frame_id)

    np.savez_compressed(
        OUT,
        points_depth_optical_m=xyz,
        rgb_image=rgb_img,
        rgb_k=np.asarray(info_msg.k, dtype=np.float64),
        rgb_d=np.asarray(info_msg.d, dtype=np.float64),
        R_rgb_from_depth=R,
        t_rgb_from_depth=p,
        meta=np.asarray(json.dumps({
            'cloud_frame_id': cloud_msg.header.frame_id,
            'cloud_stamp_ns': stamp_ns(cloud_msg),
            'cloud_width': int(cloud_msg.width),
            'cloud_height': int(cloud_msg.height),
            'cloud_point_step': int(cloud_msg.point_step),
            'cloud_is_dense': bool(cloud_msg.is_dense),
            'cloud_fields': [f.name for f in cloud_msg.fields],
            'rgb_frame_id': rgb_msg.header.frame_id,
            'rgb_stamp_ns': stamp_ns(rgb_msg),
            'rgb_encoding': rgb_msg.encoding,
            'rgb_width': int(rgb_msg.width),
            'rgb_height': int(rgb_msg.height),
            'rgb_info_frame_id': info_msg.header.frame_id,
            'rgb_info_width': int(info_msg.width),
            'rgb_info_height': int(info_msg.height),
            'rgb_distortion_model': info_msg.distortion_model,
            'extrinsic_source': src,
            'tf_static_pairs': tf_keys,
        })),
    )
    print('sampled points=%d rgb=%dx%d extrinsic=%s' % (len(xyz), rgb_img.shape[1], rgb_img.shape[0], src))


if __name__ == '__main__':
    main()
'''


def run_remote(sampler_src: str, timeout: float) -> bytes:
    """Push sampler into the arm container, run it, return the NPZ bytes."""
    from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET

    env = dict(os.environ, SSHPASS=ARM_SSH_PASSWORD)
    ssh = ['sshpass', '-e', 'ssh', '-T', '-o', 'StrictHostKeyChecking=no',
           '-o', 'ConnectTimeout=10', ROBOT_SSH_TARGET]
    tag = datetime.now().strftime('aurora_raw_cloud_%Y%m%d_%H%M%S')
    remote_dir = '/tmp/' + tag
    payload = base64.b64encode(sampler_src.encode()).decode()
    lines = [
        'set -e',
        'export ROS_DOMAIN_ID=100',
        'source /opt/ros/humble/setup.zsh',
        'source /home/ubuntu/ros2_ws/install/setup.zsh',
        'mkdir -p ' + shlex.quote(remote_dir),
        'printf %s ' + shlex.quote(payload) + ' | base64 -d > ' + shlex.quote(remote_dir + '/sampler.py'),
        'cd ' + shlex.quote(remote_dir),
        f'python3 sampler.py frame.npz {timeout:.1f}',
    ]
    shell = ('docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc '
             + shlex.quote('\n'.join(lines)))
    sample = subprocess.run(ssh + [shell], env=env, capture_output=True, text=True,
                            timeout=timeout + 90)
    if sample.returncode != 0:
        raise RuntimeError('remote sampler failed (rc=%d):\n%s\n%s'
                           % (sample.returncode, sample.stdout[-2000:], sample.stderr[-2000:]))
    archive = subprocess.run(
        ssh + ['docker exec ArmPiUltra tar -C ' + shlex.quote(remote_dir) + ' -czf - frame.npz'],
        env=env, capture_output=True, timeout=120)
    if archive.returncode:
        raise RuntimeError('archive fetch failed: ' + archive.stderr.decode(errors='replace')[-1000:])
    with tarfile.open(fileobj=io.BytesIO(archive.stdout), mode='r:gz') as bundle:
        member = bundle.getmember('frame.npz')
        if not member.isfile():
            raise ValueError('frame.npz is not a regular file')
        content = bundle.extractfile(member)
        if content is None:
            raise ValueError('missing frame.npz content')
        data = content.read()
    subprocess.run(ssh + ['docker exec ArmPiUltra rm -rf ' + shlex.quote(remote_dir)],
                   env=env, capture_output=True, timeout=60)
    return data, sample.stdout.strip()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, default=Path('/ws/docs/真机/tmp/data'))
    parser.add_argument('--timeout', type=float, default=40.0)
    parser.add_argument('--default-depth', type=float, default=0.8)
    parser.add_argument('--npz', type=Path, help='replay a previously fetched frame.npz instead of capturing')
    args = parser.parse_args()

    if args.npz:
        npz_bytes = args.npz.read_bytes()
        remote_log = 'replayed from ' + str(args.npz)
    else:
        npz_bytes, remote_log = run_remote(REMOTE_SAMPLER, args.timeout)

    with np.load(io.BytesIO(npz_bytes), allow_pickle=False) as z:
        xyz_all = z['points_depth_optical_m'].astype(np.float32)
        rgb_img = z['rgb_image']
        K = z['rgb_k'].tolist()
        D = z['rgb_d'].tolist()
        R = z['R_rgb_from_depth']
        t_vec = z['t_rgb_from_depth']
        remote_meta = json.loads(str(z['meta']))

    finite = np.isfinite(xyz_all).all(axis=1)
    nonzero = np.abs(xyz_all).sum(axis=1) > 0
    valid = finite & nonzero & (xyz_all[:, 2] > 0)
    xyz = xyz_all[valid]
    if len(xyz) == 0:
        raise RuntimeError('no valid cloud points')

    fx, fy, cx, cy = K[0], K[4], K[2], K[5]
    if not all(np.isfinite([fx, fy, cx, cy])) or fx <= 0 or fy <= 0:
        raise ValueError('invalid RGB intrinsics')

    # Reproject into the RGB frame for per-point color. Pinhole only: the
    # plumb_bob coefficients are near zero here and are recorded in metadata
    # rather than silently applied.
    in_rgb = (R @ xyz.T.astype(np.float64)).T + t_vec
    zc = in_rgb[:, 2]
    colorable = zc > 1e-6
    u = np.full(len(xyz), -1.0)
    v = np.full(len(xyz), -1.0)
    u[colorable] = in_rgb[colorable, 0] / zc[colorable] * fx + cx
    v[colorable] = in_rgb[colorable, 1] / zc[colorable] * fy + cy
    ui = np.rint(u).astype(np.int64)
    vi = np.rint(v).astype(np.int64)
    h, w = rgb_img.shape[:2]
    inside = colorable & (ui >= 0) & (ui < w) & (vi >= 0) & (vi < h)
    colors = np.full((len(xyz), 3), 140, dtype=np.uint8)
    colors[inside] = rgb_img[vi[inside], ui[inside]]

    captured = datetime.now().astimezone()
    run_id = captured.strftime('aurora_raw_cloud_%Y%m%d_%H%M%S')
    outdir = args.output_dir
    data_dir = outdir / run_id
    data_dir.mkdir(parents=True, exist_ok=True)

    # Display-only right-handed frame: depth optical (X right, Y down, Z fwd)
    # -> (X fwd, Y left, Z up). Sort by depth so a display cutoff is a prefix.
    display = np.column_stack((xyz[:, 2], -xyz[:, 0], -xyz[:, 1])).astype(np.float32)
    order = np.argsort(display[:, 0], kind='stable')
    display = np.ascontiguousarray(display[order])
    colors = np.ascontiguousarray(colors[order])
    raw_sorted = np.ascontiguousarray(xyz[order])
    inside_sorted = np.ascontiguousarray(inside[order])

    np.savez_compressed(
        data_dir / 'aurora_raw_cloud.npz',
        points_optical_m=raw_sorted,
        points_display_m=display,
        colors_rgb=colors,
        color_from_rgb_image=inside_sorted,
        rgb_image=rgb_img,
        rgb_camera_k=np.asarray(K, dtype=np.float64),
        rgb_camera_d=np.asarray(D, dtype=np.float64),
        R_rgb_from_depth=R,
        t_rgb_from_depth=t_vec,
        source_cloud_stamp_ns=np.int64(remote_meta['cloud_stamp_ns']),
        source_rgb_stamp_ns=np.int64(remote_meta['rgb_stamp_ns']),
    )
    np.savetxt(
        data_dir / 'aurora_raw_cloud.csv',
        np.column_stack((raw_sorted, colors, inside_sorted.astype(np.int8))),
        delimiter=',',
        header='x_right_m,y_down_m,z_forward_m,R,G,B,color_from_rgb_image',
        comments='', fmt=['%.6f', '%.6f', '%.6f', '%d', '%d', '%d', '%d'],
    )

    depth = raw_sorted[:, 2]
    meta = {
        'schema': 'aurora930-raw-pointcloud-viewer-v1',
        'camera': 'Aurora 930 (arm-mounted, ArmPi Ultra container)',
        'source_cloud_topic': '/depth_cam/depth_registered/points',
        'source_color_topic': '/depth_cam/rgb/image_raw',
        'source_camera_info_topic': '/depth_cam/rgb/camera_info',
        'captured_at': captured.isoformat(timespec='seconds'),
        'remote_sampler_stdout': remote_log,
        'remote': remote_meta,
        'stamp_delta_ms': (remote_meta['rgb_stamp_ns'] - remote_meta['cloud_stamp_ns']) / 1e6,
        'camera_info': {
            'width': remote_meta['rgb_info_width'], 'height': remote_meta['rgb_info_height'],
            'k': K, 'd': D, 'distortion_model': remote_meta['rgb_distortion_model'],
        },
        'point_count': int(len(xyz)),
        'published_point_count': int(len(xyz_all)),
        'dropped_nonfinite_or_zero_point_count': int(len(xyz_all) - len(xyz)),
        'colored_from_rgb_point_count': int(inside.sum()),
        'uncolored_gray_point_count': int(len(xyz) - int(inside.sum())),
        'depth_m': {
            'min': float(depth.min()),
            'p01': float(np.percentile(depth, 1)),
            'p50': float(np.percentile(depth, 50)),
            'p99': float(np.percentile(depth, 99)),
            'max': float(depth.max()),
        },
        'raw_optical_frame': '+X right, +Y down, +Z forward (depth_camera_link optical)',
        'display_frame': '+X forward, +Y left, +Z up',
        'display_transform': 'display=(z,-x,-y)',
        'cloud_construction': 'driver-published cloud consumed as-is; only non-finite/zero/non-positive-z points dropped',
        'color_construction': 'per-point reprojection into RGB image via static depth->rgb extrinsic and pinhole RGB intrinsics; pixels outside the RGB frame stay neutral gray and are flagged',
        'distortion_applied': False,
        'filters_applied': 'none; PCL/GPD/Open3D voxel, passthrough, SOR, plane removal not applied',
        'viewer_display_cutoff_m': args.default_depth,
        'viewer_data_is_full_cloud': True,
        'robot_commands_sent': False,
        'servo_or_gpd_called': False,
        'ik_called': False,
        'driver_parameters_modified': False,
        'coordinate_transform_refitted': False,
        'files': {},
    }

    subtitle = (
        f"Aurora 930 · {meta['captured_at']} · {remote_meta['cloud_frame_id']} · "
        f"{len(xyz):,} 点 · 深度 {depth.min():.2f}–{depth.max():.2f} m"
    )
    html = (HTML
            .replace('D435i 原始点云', 'Aurora 930 原始点云')
            .replace('__SUBTITLE__', subtitle)
            .replace('__DEFAULT_DEPTH__', f'{args.default_depth:.2f}')
            .replace('__POS_B64__', b64(display.astype('<f4').tobytes(order='C')))
            .replace('__COL_B64__', b64(colors.astype(np.uint8).tobytes(order='C')))
            .replace('__META__', json.dumps(meta, ensure_ascii=False, separators=(',', ':'))))
    html_path = outdir / f'{run_id}.html'
    html_path.write_text(html, encoding='utf-8')
    (data_dir / 'pointcloud_3d.html').write_text(html, encoding='utf-8')
    (data_dir / 'frame_remote.npz').write_bytes(npz_bytes)

    meta['files'] = {
        'html': str(html_path),
        'html_copy': str(data_dir / 'pointcloud_3d.html'),
        'npz': str(data_dir / 'aurora_raw_cloud.npz'),
        'csv': str(data_dir / 'aurora_raw_cloud.csv'),
        'remote_frame_npz': str(data_dir / 'frame_remote.npz'),
        'metadata': str(data_dir / 'metadata.json'),
    }
    meta['sha256'] = {
        'html': hashlib.sha256(html_path.read_bytes()).hexdigest(),
        'npz': hashlib.sha256((data_dir / 'aurora_raw_cloud.npz').read_bytes()).hexdigest(),
        'csv': hashlib.sha256((data_dir / 'aurora_raw_cloud.csv').read_bytes()).hexdigest(),
        'remote_frame_npz': hashlib.sha256(npz_bytes).hexdigest(),
    }
    (data_dir / 'metadata.json').write_text(
        json.dumps(meta, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print(json.dumps({
        'html': str(html_path), 'data_dir': str(data_dir),
        'points': len(xyz), 'published': len(xyz_all),
        'colored': int(inside.sum()), 'uncolored': int(len(xyz) - int(inside.sum())),
        'depth_m': meta['depth_m'],
    }, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
