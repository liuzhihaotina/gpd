"""lang1 语言条件评测：holdout60 同帧多 prompt。

指标（pulse，chunk0 vs 演示下一步，eval_edge 同口径）：
  - generic MAE：通用 prompt，对照 ours20a 基线
  - correct MAE：正确物体名指令
  - paraphrase stability：|a_para - a_generic| 均值（越小越稳）
  - object grounding：|a_correct - a_wrong| 均值（≈0 = 语言被忽略；显著 >0 = 语言进策略）
用法: python eval_lang.py --ckpt .../lang1/9999 --config train_ours_lang [--generic-only]
"""
from __future__ import annotations
import argparse, json, sys
from pathlib import Path
import numpy as np

sys.path.insert(0, "/root/autodl-tmp/sla")
import eval_edge as E
from openpi.training import config as _config
from openpi.policies import policy_config

OBJ_NAME = {
    "red_block_30mm": "red block", "wooden_block_40mm": "wooden block",
    "blue_cuboid_30mm": "blue cuboid", "red_cylinder_30mm": "red cylinder",
    "orange_55mm": "orange", "yellow_screwdriver_13mm": "yellow screwdriver",
    "scissors_18mm": "scissors", "yellow_eraser_20mm": "yellow eraser",
    "pen_10mm": "pen", "black_yarn_32mm": "black yarn",
    "hand_cream_30mm": "hand cream", "medicine_bottle_26mm": "medicine bottle",
    "eye_cream_15mm": "eye cream", "lip_balm_20mm": "lip balm",
    "lip_balm_18mm": "lip balm", "little_orange_45mm": "little orange",
    "green_block_30mm": "green block",
}
GENERIC = "grasp the object on the table"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", required=True)
    ap.add_argument("--config", default="train_ours_lang")
    ap.add_argument("--data", type=Path, default=Path("/root/autodl-tmp/sla/data/episodes"))
    ap.add_argument("--ids-file", type=Path, default=Path("/root/autodl-tmp/sla/edge60.txt"))
    ap.add_argument("--generic-only", action="store_true")
    ap.add_argument("--limit", type=int)
    args = ap.parse_args()

    cfg = _config.get_config(args.config)
    policy = policy_config.create_trained_policy(cfg, args.ckpt, repack_transforms=cfg.data.repack_transforms)
    want = {l.strip() for l in args.ids_file.read_text().split() if l.strip()}
    ids = [i for i in sorted(want) if (args.data / i / "steps.jsonl").exists()]
    if args.limit:
        ids = ids[:args.limit]
    objs = list(OBJ_NAME)

    rows = []
    for eid in ids:
        ep = args.data / eid
        steps = [json.loads(l) for l in (ep / "steps.jsonl").open() if l.strip()]
        mf = ep / "meta.json"
        obj = json.load(mf.open())["index"].get("object", "") if mf.exists() else ""
        name = OBJ_NAME.get(obj)
        wrong = next((OBJ_NAME[o] for o in objs if o != obj and OBJ_NAME[o] != name), None)
        for j, s in enumerate(steps):
            if not (ep / "frames" / s["frame"]).exists():
                continue
            obs = E.obs_of(ep, s)
            nxt = steps[min(j + 1, len(steps) - 1)]
            demo = np.array([float(nxt["axes"][k]) for k in E.ORDER], np.float32)

            def infer(prompt):
                o = dict(obs); o["prompt"] = prompt
                return np.asarray(policy.infer(o)["actions"][0])[:6] * 1000.0

            a_gen = infer(GENERIC)
            rec = {"eid": eid, "obj": obj, "mae_gen": float(np.abs(a_gen - demo).mean())}
            if not args.generic_only and name:
                a_cor = infer(f"grasp the {name}")
                paras = [infer(t.format(o=name)) for t in (
                    "grasp the {o}", "pick up the {o}", "grab the {o}", "take the {o}",
                    "lift the {o}", "grasp the {o} on the table", "pick up the {o} from the table")]
                rec["mae_cor"] = float(np.abs(a_cor - demo).mean())
                rec["para_stab"] = float(np.abs(paras[1] - a_gen).mean())
                rec["para7_std"] = float(np.mean(np.std(np.stack(paras), axis=0)))
                if wrong:
                    a_wr = infer(f"grasp the {wrong}")
                    rec["ground"] = float(np.abs(a_cor - a_wr).mean())
                    rec["mae_wrong"] = float(np.abs(a_wr - demo).mean())
            rows.append(rec)
        print(f"{eid} done ({len(rows)} frames)", flush=True)

    n = len(rows)
    print(f"\n{n} 帧 / {len(ids)} 集（edge60 holdout）")
    print(f"generic MAE: {np.mean([r['mae_gen'] for r in rows]):.1f} pulse")
    if not args.generic_only:
        cor = [r for r in rows if "mae_cor" in r]
        print(f"correct-object MAE: {np.mean([r['mae_cor'] for r in cor]):.1f} pulse (n={len(cor)})")
        print(f"paraphrase stability |a_para-a_gen|: {np.mean([r['para_stab'] for r in cor]):.1f} pulse")
        print(f"7-phrasing action std: {np.mean([r['para7_std'] for r in cor]):.1f} pulse")
        gr = [r["ground"] for r in rows if "ground" in r]
        if gr:
            print(f"object grounding |a_correct-a_wrong|: {np.mean(gr):.1f} pulse (≈0=语言被忽略)")
            print(f"wrong-object MAE: {np.mean([r['mae_wrong'] for r in rows if 'mae_wrong' in r]):.1f} pulse（判据：错误≈退化）")
    out = Path(args.ckpt) / "eval_lang.json"
    json.dump({"ckpt": args.ckpt, "frames": n, "rows": rows}, open(out, "w"), indent=1)
    print("saved:", out)


if __name__ == "__main__":
    main()
