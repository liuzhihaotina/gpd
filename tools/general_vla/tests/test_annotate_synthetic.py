"""合成一集 place_side，验证阶段反推（离线单元测试，不碰真机）。

    python3 tests/test_annotate_synthetic.py
期望：close/lift/transport/release 齐全；handover 缺 air_grasp；push 缺 push。
"""
import json, pathlib, sys, tempfile

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'src'))
sys.path.insert(0, '/home/dir/ws/tools/diffusion_grasp/scripts')
import arm_kinematics as K          # noqa: E402
import annotate_task_episodes as A  # noqa: E402

HOME = {'1': 220, '2': 500, '3': 112, '4': 829, '5': 591, '6': 496}


def build() -> pathlib.Path:
    close = K.ik(0.20, 0.0, 0.030, 170)          # 指尖 z≈30mm（桌面抓取）
    lift = K.ik(0.20, 0.0, 0.075, 170)           # 抬起 z≈75mm
    rise = K.ik(0.20, -0.06, 0.10, 170)          # 松爪后升起、横移
    C = {**close, '1': 520}
    L = {**lift, '1': 520}
    M = {**L, '6': 430}                          # 横移
    O = {**M, '1': 180}                          # 张爪
    R = {**rise, '1': 180, '6': 430}
    seq = [(HOME, 'home'), (C, 'after_close'), (L, 'after_lift'), (M, 'manual'), (O, 'open'), (R, 'manual')]
    d = pathlib.Path(tempfile.mkdtemp()) / '20991231_000001_manual'
    (d / 'frames').mkdir(parents=True)
    with (d / 'steps.jsonl').open('w') as f:
        for i, (ax, tag) in enumerate(seq):
            f.write(json.dumps({'i': i, 'frame': f'{i:03d}.jpg', 'axes': {k: int(v) for k, v in ax.items()},
                                'features': {}, 'delta': {}, 'close': ax['1'] > 450, 'next_tag': tag}) + '\n')
    (d / 'label.json').write_text(json.dumps({'success': True, 'label_source': 'synthetic'}))
    return d


def main() -> int:
    ann = A.analyse(build())
    ph = ann['phases']
    checks = [
        ('close 检测', 'close' in ph),
        ('lift 检测', 'lift' in ph),
        ('transport 检测', 'transport' in ph),
        ('release 检测', 'release' in ph),
        ('松爪位姿取自持物快照', ph.get('release_pose_idx') == ph.get('release', 0) - 1),
        ('place_side 不缺阶段', A.missing_phases('place_side', ph) == []),
        ('handover 缺 air_grasp（桌面抓不误判）', A.missing_phases('handover_static', ph) == ['air_grasp']),
        ('push 缺 push', A.missing_phases('push_side', ph) == ['push']),
        ('close_z 记录', 'close_z_mm' in ann and 20 <= ann['close_z_mm'] <= 45),
        ('target_xy 与闭爪位不同', ann.get('target_xy_mm') != ann.get('grasp_xy_mm')),
    ]
    bad = 0
    for name, ok in checks:
        print(('  ok   ' if ok else '  FAIL ') + name)
        bad += 0 if ok else 1
    print(json.dumps({k: ph[k] for k in ph}, ensure_ascii=False))
    return 1 if bad else 0


if __name__ == '__main__':
    raise SystemExit(main())
