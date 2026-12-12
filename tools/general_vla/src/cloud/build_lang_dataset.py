"""构建 ours_lerobot_lang：743 训练集补语言多样性（单变量：仅任务字符串，动作/图像不动）。

背景：ours_lerobot total_tasks=1（全 'grasp the object on the table'）→ LoRA 学不到语言条件。
每集 meta.json index.object（17 物体，human 标注）→ 物体名指令 + 7 种措辞，按 episode id 哈希确定性分配；
20% 保留原通用 prompt（不丢通用抓取能力）。
改写 meta/tasks.jsonl + meta/episodes.jsonl + 743 个 parquet 的 task_index 列。
episode_index→episode_id 映射用长度序列校验（与 sorted episodes 目录比对），不符即中止。
"""
import collections, hashlib, json, pathlib, shutil, sys
import pyarrow.parquet as pq
import pyarrow as pa

SRC = pathlib.Path("/root/autodl-tmp/sla/data/ours_lerobot")
DST = pathlib.Path("/root/autodl-tmp/sla/data/ours_lerobot_lang")
EPISODES = pathlib.Path("/root/autodl-tmp/sla/data/episodes")
GENERIC = "grasp the object on the table"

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
TEMPLATES = [
    "grasp the {o}", "pick up the {o}", "grab the {o}", "take the {o}",
    "lift the {o}", "grasp the {o} on the table", "pick up the {o} from the table",
]


def h(s: str) -> int:
    return int(hashlib.sha256(s.encode()).hexdigest()[:8], 16)


def main():
    if DST.exists():
        sys.exit(f"FATAL: {DST} exists, remove or rename first (防误用旧数据)")
    eps_meta = [json.loads(l) for l in (SRC / "meta/episodes.jsonl").open() if l.strip()]
    n = len(eps_meta)
    # episode_index -> episode_id：(长度, 首帧 state) 精确匹配（state=ORDER 顺序 pulses/1000）
    import pyarrow.parquet as _pq
    ORDER = ('2', '3', '4', '5', '6', '1')
    index = {}
    for d in EPISODES.iterdir():
        if not (d / "steps.jsonl").exists():
            continue
        lines = [json.loads(l) for l in (d / "steps.jsonl").open() if l.strip()]
        key = (len(lines), tuple(tuple(round(float(s["axes"][k]) / 1000, 3) for k in ORDER) for s in lines))
        index.setdefault(key, []).append(d.name)
    ids = []
    pfiles = sorted((SRC / "data").rglob("*.parquet"))
    assert len(pfiles) == n
    for p in pfiles:
        tb = _pq.read_table(p, columns=["observation.state"])
        seq = tuple(tuple(round(float(x), 3) for x in row.as_py()) for row in tb.column("observation.state"))
        cand = index.get((tb.num_rows, seq), [])
        if not cand:
            sys.exit(f"FATAL: mapping missing for {p.name}")
        if len(cand) > 1:
            objs = {json.load((EPISODES / c / "meta.json").open())["index"].get("object") for c in cand}
            if len(objs) > 1:
                sys.exit(f"FATAL: ambiguous mapping across objects for {p.name}: {cand}")
        ids.append(cand[0])
    print(f"mapping verified by (length, first-state): {n} episodes, {len(set(ids))} unique")

    # 分配任务
    ep_tasks, obj_of = [], {}
    n_unlabeled = 0
    for eid in ids:
        mf = EPISODES / eid / "meta.json"
        obj = json.load(mf.open())["index"].get("object", "") if mf.exists() else ""
        obj_of[eid] = obj or "UNLABELED"
        name = OBJ_NAME.get(obj)
        if name is None:
            n_unlabeled += 1
            ep_tasks.append(GENERIC)  # 无物体标注不猜，保留通用 prompt
            continue
        if h(eid) % 5 == 0:
            task = GENERIC
        else:
            task = TEMPLATES[h(eid) % len(TEMPLATES)].format(o=name)
        ep_tasks.append(task)
    print(f"unlabeled episodes kept generic: {n_unlabeled}")

    tasks = sorted(set(ep_tasks))
    tidx = {t: i for i, t in enumerate(tasks)}
    print(f"unique tasks: {len(tasks)}; generic fraction: {ep_tasks.count(GENERIC)/n:.0%}")
    per_obj = collections.defaultdict(set)
    for eid, t in zip(ids, ep_tasks):
        per_obj[obj_of[eid]].add(t)
    print("phrasings per object:", {k: len(v) for k, v in sorted(per_obj.items())})

    shutil.copytree(SRC, DST)
    # meta（先断硬链接再写）
    (DST / "meta/tasks.jsonl").unlink()
    with (DST / "meta/tasks.jsonl").open("w") as f:
        for t, i in tidx.items():
            f.write(json.dumps({"task_index": i, "task": t}) + "\n")
    (DST / "meta/episodes.jsonl").unlink()
    with (DST / "meta/episodes.jsonl").open("w") as f:
        for e, t in zip(eps_meta, ep_tasks):
            e = dict(e); e["tasks"] = [t]
            f.write(json.dumps(e) + "\n")
    info = json.load((DST / "meta/info.json").open())
    info["total_tasks"] = len(tasks)
    (DST / "meta/info.json").unlink()
    json.dump(info, (DST / "meta/info.json").open("w"), indent=2)

    # parquet task_index
    files = sorted((DST / "data").rglob("*.parquet"))
    assert len(files) == n, f"parquet count {len(files)} != {n}"
    for p in files:
        ei = int(p.stem.split("_")[1])
        tb = pq.read_table(p)
        col = pa.array([tidx[ep_tasks[ei]]] * tb.num_rows, type=pa.int64())
        idx = tb.schema.get_field_index("task_index")
        tb = tb.set_column(idx, "task_index", col)
        tmp = p.with_suffix(".tmp")
        pq.write_table(tb, tmp)
        tmp.replace(p)
    # 校验
    for p in files[:3] + files[-3:]:
        ei = int(p.stem.split("_")[1])
        got = pq.read_table(p, columns=["task_index"]).column("task_index")[0].as_py()
        assert got == tidx[ep_tasks[ei]], f"verify fail {p}"
    json.dump({"source": str(SRC), "n_episodes": n, "n_tasks": len(tasks),
               "generic_fraction": ep_tasks.count(GENERIC) / n,
               "unlabeled_kept_generic": n_unlabeled,
               "templates": TEMPLATES, "object_names": OBJ_NAME,
               "note": "actions/images unchanged; only task strings diversified"},
              (DST / "LANG_BUILD.json").open("w"), indent=2, ensure_ascii=False)
    print(f"DONE: {DST} ({n} eps, {len(tasks)} tasks)")


if __name__ == "__main__":
    main()
