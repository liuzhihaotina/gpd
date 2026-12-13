#!/usr/bin/env python3
"""measure_objects.py — 从一帧 D435i（彩色 + 对齐深度 + 平面）量出物体的桌面坐标。

用途：采集前量 A、B 的位置，写进批次元数据；事后可回答两个问题：
  ① 这集的 A 是否真的被放到了 B 左侧（标签真假）
  ② A 一开始是否已经在 B 左边（该不该跳过这一集）

用法（在线，直接抓一帧）:
    ROS_DOMAIN_ID=100 FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
      python3 src/measure_objects.py --red 红 --green 绿

用法（离线，用已存的 npz + 照片）:
    python3 src/measure_objects.py --npz <frame>_depth.npz --image <frame>_ext.jpg \
        --colors red green

输出：每个颜色的 {px, uv, xy_mm(相机系), height_mm}，以及两两之间的左右关系。
"""
from __future__ import annotations
import argparse, json, sys
from pathlib import Path
import numpy as np

DG = Path('/home/dir/ws/tools/diffusion_grasp')
sys.path.insert(0, str(DG / 'scripts'))

COLOURS = {   # 与 run_v2.SERVO_COLORS 同一套色调判断
    'red':    ((0, 70, 60), (10, 255, 255)),
    'orange': ((8, 80, 80), (25, 255, 255)),
    'yellow': ((22, 80, 80), (38, 255, 255)),
    'green':  ((40, 60, 50), (95, 255, 255)),
    'blue':   ((95, 70, 50), (130, 255, 255)),
    'purple': ((130, 50, 50), (165, 255, 255)),
    'navy':   ((95, 60, 20), (130, 255, 90)),
}


def measure(depth, K, plane, image, colour):
    import cv2
    import depth_encode as de
    hsv = cv2.cvtColor(image, cv2.COLOR_RGB2HSV)
    lo, hi = COLOURS[colour]
    mask = cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, cnt, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
    if n < 2:
        return None
    k = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    area = int(stats[k, cv2.CC_STAT_AREA])
    if area < 200:
        return None
    m = np.zeros_like(mask, bool)
    m[cv2.connectedComponents(mask, 8)[1] == k] = True
    u, v = float(stats[k, cv2.CC_STAT_LEFT]) + stats[k, cv2.CC_STAT_WIDTH] / 2, \
        stats[k, cv2.CC_STAT_TOP] + stats[k, cv2.CC_STAT_HEIGHT] / 2

    P = de.backproject(np.where(m, depth, 0.0), K)
    valid = m & np.isfinite(depth) & (depth > 0)
    if valid.sum() < 50:
        return {'px': area, 'uv': [round(float(u), 1), round(float(v), 1)], 'xy_mm': None,
                'note': 'depth invalid on mask'}
    pts = P[valid]
    zc = float(np.median(pts[:, 2]))
    xy = np.median(pts[:, :2], axis=0) * 1000.0
    height = None
    if plane is not None:
        nn, dd = plane
        h = (pts @ nn + dd) * 1000.0
        height = float(np.median(h[h > 3])) if (h > 3).sum() > 20 else None
    return {'px': area, 'uv': [round(float(u), 1), round(float(v), 1)],
            'xy_mm': [round(float(xy[0]), 1), round(float(xy[1]), 1)],
            'depth_m': round(zc, 3),
            'height_mm': None if height is None else round(height, 1)}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--npz', type=Path, help='已存的 *_depth.npz（离线）')
    ap.add_argument('--image', type=Path, help='对应的外视角 jpg（离线）')
    ap.add_argument('--colors', nargs='+', default=['red', 'green'])
    ap.add_argument('--json', action='store_true')
    args = ap.parse_args()

    from PIL import Image
    if args.npz:
        z = np.load(args.npz)
        depth, K = z['depth'], z['K']
        plane = (z['plane'][:3], float(z['plane'][3]))
        img_path = args.image or args.npz.with_name(args.npz.name.replace('_depth.npz', '_ext.jpg'))
        image = np.asarray(Image.open(img_path).convert('RGB'))
    else:
        import depth_encode as de
        got = de.grab_all()
        if not got or got[1] is None:
            print('抓不到深度帧（D435i 驱动没起？）', file=sys.stderr)
            return 1
        image, depth, K = got[0], got[1], got[2]
        plane = de.fit_plane_ransac(depth, K)

    out = {}
    for c in args.colors:
        r = measure(depth, K, plane, image, c)
        out[c] = r
        if r:
            print(f'{c:8s} px={r["px"]:6d}  uv={r["uv"]}  xy_mm={r["xy_mm"]}  '
                  f'高度={r["height_mm"]} 深={r.get("depth_m")}')
        else:
            print(f'{c:8s} 没找到（颜色阈值没命中或面积太小）')

    # 注意：这里是**相机坐标系**，不是机器人 base。相机斜俯视安装，
    # 画面左右与机器人左右会相反（2026-12-13 实测：红块画面左 → 机器人 y=+1mm，
    # 画面右 → 机器人 y=+70mm，即机器人「左」= 画面「右」）。
    # 要用机器人系判断左右，必须先标定相机→机器人外参（目前没有，见 d435i_scene.py 注释）。
    keys = [c for c in args.colors if out.get(c) and out[c].get('xy_mm')]
    if len(keys) == 2:
        a, b = keys
        dx = out[a]['xy_mm'][0] - out[b]['xy_mm'][0]
        rel = f'画面中 {a} 在 {b} 的' + ('右' if dx > 0 else '左') + f'（Δcam_x={dx:+.0f} mm，非机器人系）'
        print('关系:', rel)
        out['_relation'] = {'frame': 'camera', 'left_in_image': a if dx < 0 else b,
                            'dx_cam_mm': round(dx, 1), 'text': rel,
                            'warning': '画面左右 ≠ 机器人左右；未标定外参前不要用它判任务左右'}
    if args.json:
        print(json.dumps(out, ensure_ascii=False, indent=1))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
