#!/usr/bin/env python3
"""Before collecting: which cell is the object in, and how many episodes does it still need?

    python3 scripts/precheck_placement.py --object little_orange_45mm --prompt "an orange" --target 4

Shows the 3x3 calibrated grid with (collected / target) and the remaining count, then for
the current placement prints its cell and how many are still missing. Coverage counts come
from the u/v recorded inside each episode (detections.jsonl), same source as collect_one.

Keys: Enter = measure again, q = quit.
"""
from __future__ import annotations

import argparse
import json
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, '/ws/tools/pure_vision_grasp/scripts')

import collect_expert as CE                               # noqa: E402
import collect_one as CO                                  # noqa: E402
from detect_client import make_detector                   # noqa: E402
from probe_any import DetectorChannel                     # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--object', required=True)
    ap.add_argument('--prompt', required=True, help='what the detector looks for, e.g. "an orange"')
    ap.add_argument('--detector', choices=('cloud', 'local'), default='cloud')
    ap.add_argument('--target', type=int, default=4, help='episodes wanted per cell')
    ap.add_argument('--band', type=int, default=50, help='v band width in pixels (default 50)')
    ap.add_argument('--band-target', type=int, default=4, help='episodes wanted per v band')
    ap.add_argument('--no-robot', action='store_true',
                    help='only print the grid, never talk to the arm (keeps the lock free)')
    ap.add_argument('--source', choices=('any', 'manual', 'dagger', 'expert'), default='dagger',
                    help='count only episodes of this kind (default: dagger = correction runs)')
    args = ap.parse_args()

    law = json.loads(CE.E.LAW.read_text())
    grid = {(i, j): (ua, ub, va, vb) for i, j, ua, ub, va, vb in CE.cells(law)}

    def v_bands():
        """v is what decides the close height (ID5 vs v: r = 0.94 on the green block), so the
        3x3 grid alone hides whether the depth direction is covered. Print u-agnostic bands."""
        place = CO.episode_placements(args.object, None if args.source == 'any' else args.source)
        bands = {}
        for v in (v for _, v in place.values()):
            bands[int(v // args.band)] = bands.get(int(v // args.band), 0) + 1
        return bands

    def show():
        counts = CO.cell_counts(args.object, law, None if args.source == 'any' else args.source)
        need = {(i, j): max(0, args.target - counts[(i, j)]) for i, j in counts}
        print(f'\n{args.object}  统计 {args.source} 集  每格目标 {args.target}   （已有/目标）', flush=True)
        for j in range(3):
            cells = []
            for i in range(3):
                ua, ub, va, vb = grid[(i, j)]
                c, n = counts[(i, j)], need[(i, j)]
                mark = ' ' if n == 0 else f'差{n}'
                cells.append(f'u{ua:.0f}-{ub:.0f}: {c}/{args.target} {mark}')
            vb0, vb1 = grid[(0, j)][2], grid[(0, j)][3]
            print(f'   v{vb0:.0f}-{vb1:.0f}  ' + ' | '.join(cells))
        print(f'   合计还差 {sum(need.values())} 集', flush=True)
        bands = v_bands()
        line = []
        for b in sorted(bands) or []:
            n = bands[b]
            line.append(f'v{b * args.band:.0f}-{(b + 1) * args.band:.0f}: {n}{"" if n >= args.band_target else f" 差{args.band_target - n}"}')
        if line:
            print(f'   v 分档（目标各 {args.band_target} 集）：' + ' | '.join(line), flush=True)
        return counts, need

    counts, need = show()
    if args.no_robot:
        try:
            while input('\n回车=刷新计数  q=退出 > ').strip().lower() != 'q':
                counts, need = show()
        except EOFError:
            pass
        return

    tmp = CE.COLLECT / '_precheck'
    shutil.rmtree(tmp, ignore_errors=True)
    (tmp / 'frames').mkdir(parents=True)
    with make_detector(args.detector) as detector:
        # Open the arm channel only for the measurement and close it right after: the
        # resident server holds /tmp/servo_delta_move.lock, so leaving it open blocks
        # run_v2 in another terminal (2026-11-10 14:28).
        while True:
            counts, need = show()

            key = input('\n摆好物体：回车=测当前位置  q=退出 > ').strip().lower()
            if key == 'q':
                break
            try:
                with DetectorChannel(detector, args.prompt, tmp) as ch:
                    f = ch.call({'cmd': 'features'})
            except Exception as exc:                       # noqa: BLE001 - keep the tool usable
                print(f'   测量失败（{exc}）；机械臂忙或被占用时先按 q 退出')
                continue
                if f.get('u') is None:
                    print('   检测不到物体：挪到画面中间再试')
                    continue
                # A placement a little outside the calibrated box still lands in a known
                # cell; only refuse when it is far out (then the law does not apply at all).
                (u0, u1), (v0, v1) = law['u_range'], law['v_range']
                du, dv = (u1 - u0) / 3, (v1 - v0) / 3          # one cell
                cell = CE.cell_of(law, f['u'], f['v'])
                uc, vc = f['u'], f['v']
                out = []
                if f['u'] < u0 - 0.3 * du or f['u'] > u1 + 0.3 * du or \
                   f['v'] < v0 - 0.3 * dv or f['v'] > v1 + 0.3 * dv:
                    print(f"   u={f['u']:.0f} v={f['v']:.0f} 离标定范围太远（u {u0:.0f}-{u1:.0f}，"
                          f"v {v0:.0f}-{v1:.0f}），挪进来再试")
                    continue
                if cell is None:
                    uc = min(max(f['u'], u0), u1)
                    vc = min(max(f['v'], v0), v1)
                    cell = CE.cell_of(law, uc, vc)
                    if f['u'] != uc:
                        out.append(f'u 超出 {-f["u"] + uc:+.0f}' if f['u'] < u0 else f'u 超出 {f["u"] - uc:+.0f}')
                    if f['v'] != vc:
                        out.append(f'v 超出 {f["v"] - vc:+.0f}')
                c, n = counts[cell], need[cell]
                b = int(f['v'] // args.band)
                bn = sum(1 for _, vv in CO.episode_placements(
                    args.object, None if args.source == 'any' else args.source).values()
                    if int(vv // args.band) == b)
                print(f"   v 档 {b * args.band}-{(b + 1) * args.band}: 已有 {bn} 集"
                      f"（{'够了' if bn >= args.band_target else f'还差 {args.band_target - bn} 集'}）")
                print(f"   当前 u={f['u']:.0f} v={f['v']:.0f} → 格 {cell}"
                      f"（{grid[cell][0]:.0f}-{grid[cell][1]:.0f}, {grid[cell][2]:.0f}-{grid[cell][3]:.0f}）"
                      f"  已有 {c}/{args.target}" + (f'，本格还差 {n} 集' if n else '，本格已满'))
                if out:
                    print(f"   注意：{'，'.join(out)}，已按最近的格子算（示范覆盖范围 u {u0:.0f}-{u1:.0f} "
                          f"v {v0:.0f}-{v1:.0f}）；能挪进范围最好")
                if n == 0:
                    empt = min(need, key=lambda k: (need[k], k[1], k[0]))
                    if need[empt]:
                        print(f'   建议换格：{empt}（u≈{(grid[empt][0] + grid[empt][1]) / 2:.0f} '
                              f'v≈{(grid[empt][2] + grid[empt][3]) / 2:.0f}，还差 {need[empt]} 集）')
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == '__main__':
    main()
