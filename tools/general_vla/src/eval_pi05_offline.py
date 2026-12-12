"""P3 零样本离线对照：pi05_droid（经 :8000 websocket）vs 演示参考，eval_three_way 同口径。

参考 = 演示下一步 axes 脉冲（chunk[0] 对齐 pose[t+1]）；帧集 = labels_holdout60（60 集留出）。
指标：逐关节 MAE(pulse)、方向一致率 sign(pred-cur)==sign(demo-cur)、夹爪方向一致率。
基线：ours20a 本地教师 8.3 pulse（git 1973cc2，878 帧）。零样本跨本体，MAE 大是预期，看方向。
"""
from __future__ import annotations
import json, pathlib, sys, time
import numpy as np
from PIL import Image

sys.path.insert(0, str(pathlib.Path(__file__).parent))
from armpi_droid_mapping import ORDER, axes_to_droid_state, droid_action_to_pulses

LABELS = pathlib.Path('/home/dir/ws/backup/sla_distill/labels_holdout60')
EPI = pathlib.Path('/home/dir/ws/tools/diffusion_grasp/data/episodes')
PROMPT = 'grasp the object on the table'
MAX_FRAMES = 1200


def resize224(im):
    return np.asarray(im.convert('RGB').resize((224, 224), Image.BILINEAR), np.uint8)


def main():
    from openpi_client import websocket_client_policy
    c = websocket_client_policy.WebsocketClientPolicy(host='127.0.0.1', port=8000)
    rows = []
    t0 = time.time()
    for npz in sorted(LABELS.glob('*.npz')):
        eid = npz.stem
        ep = EPI / eid
        if not (ep / 'steps.jsonl').exists():
            continue
        steps = [json.loads(l) for l in (ep / 'steps.jsonl').open() if l.strip()]
        T = len(steps)
        for j in range(T):
            s = steps[j]
            fr = ep / 'frames'
            wpath = fr / s['frame']
            epath = fr / (s.get('frame_ext') or s['frame'])
            if not wpath.exists():
                continue
            wrist = resize224(Image.open(wpath))
            ext = resize224(Image.open(epath)) if epath.exists() else np.zeros((224, 224, 3), np.uint8)
            joints, grip = axes_to_droid_state(s['axes'])
            obs = {
                'observation/exterior_image_1_left': ext,
                'observation/wrist_image_left': wrist,
                'observation/joint_position': joints,
                'observation/gripper_position': grip,
                'prompt': PROMPT,
            }
            a = np.asarray(c.infer(obs)['actions'])          # (15, 8)
            pred = droid_action_to_pulses(a[0])
            cur = np.array([float(s['axes'][k]) for k in ORDER], np.float32)
            nxt = steps[min(j + 1, T - 1)]
            demo = np.array([float(nxt['axes'][k]) for k in ORDER], np.float32)
            # chunk 全块 MAE（对齐 pose[t+k+1]）
            chunk_err = []
            for k in range(min(15, T - 1 - j)):
                pk = droid_action_to_pulses(a[k])
                dk = np.array([float(steps[j + 1 + k]['axes'][kk]) for kk in ORDER], np.float32)
                chunk_err.append(np.abs(pk - dk))
            rows.append((demo, pred, cur, np.mean(chunk_err, axis=0) if chunk_err else np.full(6, np.nan)))
            if len(rows) % 200 == 0:
                print(f'{len(rows)} frames, {time.time()-t0:.0f}s', flush=True)
            if len(rows) >= MAX_FRAMES:
                break
        if len(rows) >= MAX_FRAMES:
            break

    G = np.stack([r[0] for r in rows]); P = np.stack([r[1] for r in rows])
    C = np.stack([r[2] for r in rows]); CK = np.stack([r[3] for r in rows])
    print(f'\n{len(G)} 帧（labels_holdout60 留出，pi05_droid 零样本，跨本体）\n')
    print(f"{'指标':<24}" + ''.join(f'{a:>8s}' for a in ORDER) + f"{'均值':>9s}")
    mae = np.abs(P - G).mean(0)
    print(f"{'chunk0 MAE vs 示范':<24}" + ''.join(f'{v:8.1f}' for v in np.append(mae, mae.mean())))
    ck = np.nanmean(CK, axis=0)
    print(f"{'chunk0-14 MAE vs 示范':<24}" + ''.join(f'{v:8.1f}' for v in np.append(ck, ck.mean())))
    # 方向一致率（demo 有动的帧）
    move = np.sign(G - C)
    agree = np.sign(P - C) == move
    nz = move != 0
    print(f"\n{'方向一致率(有动帧)':<24}" + ''.join(f'{agree[:,i][nz[:,i]].mean():8.0%}' if nz[:,i].any() else f'{"—":>8s}' for i in range(6)) + f"{agree[nz].mean():9.0%}")
    print(f"夹爪方向一致率: {agree[:,5][nz[:,5]].mean():.0%}（n={nz[:,5].sum()}）")
    print(f"\n基线对照: ours20a 本地教师 chunk0 MAE 8.3 pulse（git 1973cc2, 878 帧）")
    print(f"耗时 {time.time()-t0:.0f}s，均 {(time.time()-t0)/len(G)*1000:.0f}ms/帧（含传输）")
    out = pathlib.Path(__file__).parent.parent / 'log' / f'p3_pi05_zeroshot_{time.strftime("%Y%m%d_%H%M%S")}.json'
    json.dump({'frames': len(G), 'mae_chunk0': mae.tolist(), 'mae_chunk0_mean': float(mae.mean()),
               'mae_chunk_all': ck.tolist(), 'direction_agree': [float(agree[:,i][nz[:,i]].mean()) if nz[:,i].any() else None for i in range(6)],
               'prompt': PROMPT, 'note': 'zero-shot cross-embodiment, mapping assumptions see armpi_droid_mapping.py'},
              open(out, 'w'), indent=1, ensure_ascii=False)
    print('saved:', out)


if __name__ == '__main__':
    main()
