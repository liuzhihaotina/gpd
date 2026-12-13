#!/usr/bin/env python3
"""make_diagrams.py — 生成多样任务采集专题的全局图（graphviz）。

用法: python3 src/make_diagrams.py
输出: docs/plan/40_多样任务采集/assets/*.png
字体: WenQuanYi Zen Hei（系统已装）
"""
from __future__ import annotations
import pathlib, subprocess

OUT = pathlib.Path(__file__).resolve().parents[1] / 'docs/plan/40_多样任务采集/assets'
FONT = 'WenQuanYi Zen Hei'

HEAD = f'''
  graph [fontname="{FONT}", fontsize=13, labelloc=t, nodesep=0.35, ranksep=0.55, bgcolor="white"];
  node  [fontname="{FONT}", fontsize=11, shape=box, style="rounded,filled", penwidth=1.3];
  edge  [fontname="{FONT}", fontsize=10, color="#5a6472", arrowsize=0.7];
'''

C = {  # 配色
    'op':    '#FFE8CC',   # 操作员
    'script':'#D6E9FF',   # 脚本
    'robot': '#E2F5DE',   # 机器人/硬件
    'data':  '#F2E6FF',   # 数据
    'train': '#FFF3C4',   # 训练
    'gate':  '#FFD6D6',   # 验收/判据
    'note':  '#EEEEEE',
}


def run(name: str, dot: str):
    p = OUT / f'{name}.png'
    src = dot.encode()
    r = subprocess.run(['dot', '-Tpng', f'-Gdpi=115', '-o', str(p)], input=src,
                       capture_output=True)
    if r.returncode != 0:
        raise SystemExit(f'{name} failed: {r.stderr.decode()[:400]}')
    print(f'{p.relative_to(OUT.parents[3])}  {p.stat().st_size/1024:.0f} KB')


# ── 图1 端到端流程 ───────────────────────────────────────────────
run('01_flow', f'''digraph G {{
  {HEAD}
  label="图1 · 多样任务采集：端到端流程";
  rankdir=TB;

  op    [label="操作员\\n摆物体 / 按回车 / y-n 判定", fillcolor="{C['op']}"];
  c21   [label="21_collect_task.sh\\n(task, A, B, n)", fillcolor="{C['script']}"];
  cm    [label="collect_manual.py\\n逐步读数 + 存帧", fillcolor="{C['script']}"];
  arm   [label="机械臂 + D435i\\n腕图 / 外视角 / 深度编码", fillcolor="{C['robot']}"];
  col   [label="data/collect/<date>/\\nepisodes/  rejected/", fillcolor="{C['data']}"];
  bd    [label="build_dataset.py\\n→ data/episodes/<id>/\\n+ index.csv", fillcolor="{C['script']}"];
  ann   [label="annotate_task_episodes.py\\nID1+FK 反推阶段\\n算 target_xy", fillcolor="{C['script']}"];
  gate  [label="验收门\\n每任务 ≥35 集合格", fillcolor="{C['gate']}"];
  ler   [label="to_lerobot.py\\n+ relabel_tasks.py\\n每集自己的任务串", fillcolor="{C['script']}"];
  cloud [label="云 5090\\nSLA_base + LoRA\\n10k 步 ≈ 2.7 h", fillcolor="{C['train']}"];
  serve [label="230 本机 :18000\\nwebsocket 教师/策略\\n~150 ms/帧", fillcolor="{C['train']}"];
  real  [label="真机 run_v2\\n指令+3路图像+state\\n6 道护栏", fillcolor="{C['robot']}"];

  op -> c21 -> cm -> arm -> col -> bd -> ann -> gate -> ler -> cloud -> serve -> real;
  real -> op [style=dashed, label="下一集", constraint=false];
  gate -> bd [style=dotted, label="不过：补采", color="#c0392b"];
}}''')


# ── 图2 任务覆盖 ─────────────────────────────────────────────────
run('02_tasks', f'''digraph G {{
  {HEAD}
  label="图2 · 5 类任务 + 旧数据，及各自必需阶段";
  rankdir=LR;
  node [shape=record, style="rounded,filled"];

  t1 [label="{{T1 place_side|放 A 到 B 左侧|close · lift · transport · release|40 集}}", fillcolor="{C['data']}"];
  t2 [label="{{T2 place_in|把 A 放进容器|close · lift · transport · release(z≥15mm)|40 集}}", fillcolor="{C['data']}"];
  t3 [label="{{T3 push_side|不闭爪，低位横推|push(xy≥30mm)|40 集}}", fillcolor="{C['data']}"];
  t4 [label="{{T4 stack|把 A 叠到 B 上|close · lift · transport · release(z≈B 顶面)|40 集}}", fillcolor="{C['data']}"];
  t5 [label="{{T5 handover_static|从静止的人手接物|close(z≥20mm) · lift · release|40 集}}", fillcolor="{C['data']}"];
  old[label="{{旧 857 集|抓取→抬升（止于此）|close · lift|task=grasp}}", fillcolor="#FFFFFF"];

  excl [label="排除（物理做不到）\\n· 侧向插入（缺腕侧摆）\\n· 动态交接（无力/触觉闭环）\\n· 竖直立放（腕滚 ±90°）",
        fillcolor="{C['gate']}", shape=box];
  t1 -> excl [style=invis]; t2 -> excl [style=invis]; t4 -> excl [style=invis];
  {{rank=same; t1; t2; t3; t4; t5; old;}}
}}''')


# ── 图3 如何增添任务 ─────────────────────────────────────────────
run('03_add_task', f'''digraph G {{
  {HEAD}
  label="图3 · 增添一类新任务：只改两处代码";
  rankdir=TB;

  a [label="新任务想法", fillcolor="{C['op']}"];
  b [label="能否被现有动作原语覆盖？\\n(抓 / 抬 / 横移 / 张开 / 不闭爪推)", fillcolor="{C['note']}", shape=diamond];
  no[label="记入排除清单\\n（需力控 / 侧摆 / 动态）", fillcolor="{C['gate']}"];
  c [label="① annotate_task_episodes.py\\nREQUIRED['新任务'] = [阶段...]\\nINSTRUCTIONS['新任务'] = [指令模板...]", fillcolor="{C['script']}"];
  d [label="② 21_collect_task.sh\\ncase 里加一段操作提示 HINT", fillcolor="{C['script']}"];
  e [label="③ 采一批 10 集\\n→ 22_build_task_dataset.sh --lerobot", fillcolor="{C['data']}"];
  f [label="annotate 自动按 REQUIRED 判阶段\\n不需要改数据集代码", fillcolor="{C['note']}"];

  a -> b; b -> no [label="不能"]; b -> c [label="能"];
  c -> d -> e -> f;
}}''')


# ── 图4 打标签 ───────────────────────────────────────────────────
run('04_label', f'''digraph G {{
  {HEAD}
  label="图4 · 打标签：全部由轨迹反推，操作员不填表";
  rankdir=TB;

  steps [label="每集 steps.jsonl\\n（每步：帧 + 6 路舵机读数）", fillcolor="{C['data']}"];
  fk    [label="FK(ID3,ID4,ID5,ID6)\\n→ 每步 (x,y,z) mm", fillcolor="{C['script']}"];
  id1   [label="ID1 序列\\n单步 +25 且 >450 → close\\nclose 后单步 −25 → release", fillcolor="{C['script']}"];
  ph    [label="{{阶段判定|close: 闭爪瞬间|lift: close 后 z 升 ≥5mm|transport: lift→release xy ≥15mm|air_grasp: close 时 z ≥20mm|release_above: release 时 z ≥15mm|retreat: release 后 z 升 ≥10mm}}", fillcolor="{C['script']}", shape=record];
  ann   [label="annotation.json\\nphases / grasp_xy /\\ntarget_xy / target_z / instruction", fillcolor="{C['data']}"];
  chk   [label="验收门\\nREQUIRED[task] 阶段齐全\\n且 label.json success=True", fillcolor="{C['gate']}"];
  rep   [label="task_annotation_report.csv\\n逐集 合格 / 缺哪个阶段", fillcolor="{C['data']}"];

  steps -> fk; steps -> id1; fk -> ph; id1 -> ph; ph -> ann -> chk -> rep;
}}''')


# ── 图5 存储与管线 ───────────────────────────────────────────────
run('05_storage', f'''digraph G {{
  {HEAD}
  label="图5 · 数据管线与存储位置（本机 230）";
  rankdir=TB;
  node [shape=box, style="rounded,filled"];

  subgraph cluster_local {{
    label="230 本机"; fontname="{FONT}"; style="rounded,dashed"; color="#9aa3b4";
    col [label="diffusion_grasp/data/collect/<date>/\\n├ episodes/<stamp>/\\n│   frames/ steps.jsonl label.json\\n└ rejected/<stamp>/", fillcolor="{C['data']}"];
    eps [label="diffusion_grasp/data/episodes/<id>/\\n├ frames/ steps.jsonl\\n└ ../../index.csv\\n（build_dataset 会 rmtree 重建这棵树）", fillcolor="{C['data']}"];
    ann [label="general_vla/data/annotations/<id>.json  ★新增\\nphases / grasp_xy / target_xy / instruction\\n（放这里才不会被子重建清掉）", fillcolor="{C['data']}"];
    rep [label="data/episodes/\\ntask_annotation_report.csv", fillcolor="{C['data']}"];
    bat [label="general_vla/data/task_batches/\\n<task>_<ts>.json", fillcolor="{C['data']}"];
    tm  [label="general_vla/data/task_map.json", fillcolor="{C['data']}"];
    ler [label="general_vla/data/lerobot_tasks/\\nmeta/ data/chunk-000/ videos/", fillcolor="{C['train']}"];
  }}
  subgraph cluster_cloud {{
    label="云 5090 (sc14779)"; fontname="{FONT}"; style="rounded,dashed"; color="#9aa3b4";
    d1 [label="/root/autodl-tmp/sla/data/ours_tasks/", fillcolor="{C['train']}"];
    d2 [label="assets/ours_tasks/norm_stats.json", fillcolor="{C['train']}"];
    d3 [label="ckpt/train_ours_task/<exp>/<step>/\\n8.9 GB/档", fillcolor="{C['train']}"];
  }}
  c21 [label="21_collect_task.sh", fillcolor="{C['script']}"];
  b22 [label="22_build_task_dataset.sh\\n（串起 4 步）", fillcolor="{C['script']}"];

  c21 -> col; c21 -> bat;
  col -> eps [label="build_dataset.py"];
  ann -> rep [label="验收"]; eps -> ann [label="annotate"];
  bat -> tm [label="生成映射"];
  tm -> rep [label="驱动标注"];
  eps -> ler [label="to_lerobot + relabel"];
  ler -> d1 [label="scp"];
  d1 -> d2 [label="compute_norm_stats"];
  d1 -> d3 [label="train_ours_task"];
}}''')


# ── 图6 旧数据合并 ───────────────────────────────────────────────
run('06_merge', f'''digraph G {{
  {HEAD}
  label="图6 · 旧 857 集如何合并（不转换，只在 LeRobot 层引用）";
  rankdir=TB;
  node [shape=box, style="rounded,filled"];

  subgraph cluster_ok {{
    label="三项一致 → 可直接混"; fontname="{FONT}"; style="rounded"; color="#2e8b57";
    a1 [label="动作空间\\n6 维 ID2/3/4/5/6/ID1\\n脉冲/1000，前 5 维 delta", fillcolor="#E8F8EE"];
    a2 [label="观测\\n外视角 + 腕 + 深度编码\\n224×224", fillcolor="#E8F8EE"];
    a3 [label="归一化\\nassets/ours 或重算", fillcolor="#E8F8EE"];
  }}
  old [label="旧 857 集\\n无 annotation.json\\n10 步（到 lift）", fillcolor="#FFFFFF"];
  new [label="新任务集\\n有 annotation.json\\n20–30 步（到 release）", fillcolor="{C['data']}"];
  rel [label="relabel_tasks.py\\n缺 annotation → 回落任务串\\n'grasp the object on the table'", fillcolor="{C['script']}"];
  tasks [label="tasks.jsonl 并存：\\ngrasp + place_side + place_in + push_side + stack + handover", fillcolor="{C['data']}"];
  mix [label="混采比例 grasp : 新任务 ≈ 3 : 7\\n--duplicate-ids 重复列出 grasp 集 = 过采样", fillcolor="{C['train']}"];
  out [label="train_ours_task（prompt_from_task=True）\\n每集读自己的任务串", fillcolor="{C['train']}"];

  old -> rel; new -> rel; rel -> tasks -> mix -> out;
  a1 -> old [style=invis]; a2 -> old [style=invis]; a3 -> old [style=invis];
  donot [label="不要做：\\n① 把旧集任务串改成「放左侧」（旧轨迹无放置段）\\n② 把 rejected 混进训练\\n③ 改旧集 steps/帧文件（源数据不动）", fillcolor="{C['gate']}"];
  mix -> donot [style=dashed, label="反例"];
}}''')


# ── 图7 训练接入 ─────────────────────────────────────────────────
run('07_train', f'''digraph G {{
  {HEAD}
  label="图7 · 如何加入训练（SLA_base + LoRA，云 5090）";
  rankdir=TB;

  d [label="ours_tasks/（LeRobot）\\n每集独立 task_index", fillcolor="{C['data']}"];
  n [label="compute_norm_stats\\n→ assets/ours_tasks", fillcolor="{C['script']}"];
  c [label="external_config/train_ours_task.py\\n复制 train_ours 改 3 处：\\nname / repo_id / asset_id", fillcolor="{C['script']}"];
  cfg [label="{{关键超参|LoRA gemma_2b + gemma_300m|freeze_filter 同源（错→OOM）|horizon 50 不动|batch 8 / 10k 步 / cosine|save 5k}}", shape=record, fillcolor="{C['train']}"];
  run [label="scripts/train.py train_ours_task\\n--exp_name task1", fillcolor="{C['script']}"];
  ck  [label="ckpt/train_ours_task/task1/\\n{5000, 9999}", fillcolor="{C['train']}"];

  d -> n; d -> c; c -> cfg -> run -> ck; n -> run [style=dashed];
  note [label="显存 30.1/32 GB\\n1.0 it/s ⇒ 10k 步 ≈ 2.7 h", fillcolor="{C['note']}"];
  run -> note [style=dotted, constraint=false];
}}''')


# ── 图8 推理 ─────────────────────────────────────────────────────
run('08_infer', f'''digraph G {{
  {HEAD}
  label="图8 · 推理怎么用（局域网，230 出算力，真机出动作）";
  rankdir=TB;

  cmd [label="指令（与训练模板同族）\\nput the red block on the\\nleft side of the green block", fillcolor="{C['op']}"];
  img [label="3 路 224×224\\n外视角 / 腕 / 深度编码", fillcolor="{C['robot']}"];
  st  [label="state 6 维\\n关节+夹爪 脉冲/1000", fillcolor="{C['robot']}"];
  srv [label="serve_policy :18000\\nSLA_base+LoRA task1\\n~150 ms → (50,6) 块", fillcolor="{C['train']}"];
  exe [label="run_v2 chunk=2\\n反归一化 → 脉冲", fillcolor="{C['script']}"];
  grd [label="6 道护栏\\n舵机包络/单步 delta/ID5 地板/\\nFK z≥12mm/限速/门停止", fillcolor="{C['gate']}"];
  act [label="真机动作\\n闭爪 / 张爪 / 抬离", fillcolor="{C['robot']}"];
  res [label="result.json\\nsuccess / id1_closed / served_model", fillcolor="{C['data']}"];

  cmd -> srv; img -> srv; st -> srv; srv -> exe -> grd -> act -> res;
  warn [label="注意\\n① 换措辞可以，换指令结构会失接地（lang1 已证）\\n② 首帧有预热（加载 ~11 s），先 warm-up\\n③ 执行前缀 K 步再重规划，K∈{8,16,24}", fillcolor="{C['note']}"];
  srv -> warn [style=dotted, constraint=false];
}}''')


if __name__ == '__main__':
    print('done ->', OUT)
