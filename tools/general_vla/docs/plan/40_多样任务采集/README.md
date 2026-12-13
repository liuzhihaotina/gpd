# 多样任务采集 · 专题总览

> 目标：把数据从「只会抓取」升级到「能完成任务」——放 A 到 B 左侧、放进容器、叠放、推、从手里接。
> 决策前提：基座继续用 **SLA_base / π0.5 3B**（见 `../00_立项与路线/决策记录_SLA而非Kairos.md`）。
> 本目录：`README.md`（本文件，流程图）· `任务定义与协议.md`（5 任务细节）· `数据存储与合并.md`（存在哪、旧数据怎么用）

---

## 图 1 · 端到端流程（谁做什么）

```
  ┌──────────────┐   ┌──────────────┐   ┌──────────────┐   ┌──────────────┐
  │ 操作员(用户)  │   │  21_collect   │   │ 机械臂+相机   │   │  data/collect │
  │ 摆物体/按回车 │──▶│  _task.sh     │──▶│ collect_manual│──▶│ <date>/       │
  └──────────────┘   └──────────────┘   └──────────────┘   └──────┬───────┘
                                                                  │
  ┌───────────────────────────────────────────────────────────────▼────────┐
  │ 22_build_task_dataset.sh  (一条命令串起下面四步)                          │
  │   1. build_dataset.py      collect → data/episodes/<id>/ + index.csv    │
  │   2. 生成 task_map.json    本批 episode_id → {task, A, B, relation}      │
  │   3. annotate_task_episodes.py --write --check                           │
  │        · 阶段反推 (close/lift/transport/release/air_grasp)               │
  │        · grasp_xy / target_xy / target_z 由 FK 算                        │
  │        · 验收门：每任务 ≥35 集合格，否则 FAIL 不往下走                     │
  │   4. [--lerobot] to_lerobot.py + relabel_tasks.py                        │
  │        每集写自己的任务串（破单 prompt 限制）                             │
  └───────────────────────────────┬──────────────────────────────────────────┘
                                  │  data/lerobot_tasks/
                  ┌───────────────▼────────────────┐
                  │ 云 5090：SLA_base + LoRA       │
                  │ train_ours_task（horizon 50）  │
                  │ 10k 步 ≈ 2.7 h                 │
                  └───────────────┬────────────────┘
                                  │ ckpt
                  ┌───────────────▼────────────────┐
                  │ 本机 230：19_serve_local_teacher│
                  │  :18000 websocket（~150 ms/帧） │
                  └───────────────┬────────────────┘
                                  │ 指令 + 图像 + state
                  ┌───────────────▼────────────────┐
                  │ 真机：run_v2 --policy remote    │
                  │  护栏 6 道 + 人按回车放行        │
                  └────────────────────────────────┘
```

## 图 2 · 任务覆盖（5 类，各 40 集）

```
  任务            动作模式                必需阶段                        臂能力约束
  ────────────    ────────────────────    ──────────────────────────      ─────────────────
  T1 place_side   抓→抬→横移→落到桌面     close lift transport release    腕滚 ID2 定朝向
  T2 place_in     抓→抬→到容器口上方      close lift transport release↑    release z ≥15mm
  T3 push_side    不闭爪→低位横推          push(无 close，xy≥30mm)         只靠平移，无抓取
  T4 stack        抓→抬到 B 顶面→缓降      close lift transport release↑    release z ≈ B 顶面
  T5 handover     空中抓(人手静止)→抬→放    close(air) lift release          z≥20mm 时闭爪
  ────────────    ────────────────────    ──────────────────────────      ─────────────────
  旧 857 集       抓→抬（止于此）          close lift                      归入 task=grasp
```

排除（物理做不到，别反复讨论）：侧向插入（缺腕侧摆）、动态交接（无力/触觉闭环）、竖直立放（腕滚仅 ±90° + 平行夹爪精度不足）。

## 图 3 · 怎么增添新任务（加一类任务只改两处）

```
  新任务想法
     │
     ├─▶ ① 能不能被现有动作原语覆盖？
     │      ├─ 能 → 走下面
     │      └─ 不能（需力控/侧摆/动态）→ 记进"排除清单"，不采
     │
     ├─▶ ② 在 src/annotate_task_episodes.py 的 REQUIRED 加一行
     │         '我的任务': ['close','lift','transport','release']   ← 验收判据
     │      在 INSTRUCTIONS 加一行
     │         '我的任务': ['do X with the {A}', '...']              ← 指令模板
     │
     ├─▶ ③ 在 src/command/21_collect_task.sh 的 case 里加分支
     │         my_task) HINT="动作要点..." ;;                        ← 操作提示
     │
     └─▶ ④ 跑一批：21_collect_task.sh my_task <A> <B> 10 → 22_build... --lerobot
            （annotate 会自动按 REQUIRED 判阶段；不用改数据集代码）
```

## 图 4 · 怎么打标签（全自动，操作员不填表）

```
  每集 steps.jsonl（每步：帧 + 舵机读数）
        │
        ├── FK(axes 3,4,5,6) ──▶ (x,y,z) 每步三维坐标
        │
        ├── ID1 序列 ──┬─ 单步 ≥ +25 且终值 >450 ──▶ close_idx
        │              └─ close 之后单步 ≤ −25   ──▶ release_idx
        │
        ├── close 后 z 升 ≥5mm ─────────────────▶ lift
        ├── lift↔release 间 xy 位移 ≥15mm ──────▶ transport
        ├── close 时 z ≥20mm ───────────────────▶ air_grasp
        ├── release 时 z ≥15mm ─────────────────▶ release_above_table
        └── release 后 z 升 ≥10mm ──────────────▶ retreat
              │
              ▼
   annotation.json {phases, grasp_xy_mm, target_xy_mm, target_z_mm, instruction[]}
              │
              ▼
   验收：REQUIRED[task] 全部阶段都在 → 合格；label.json success=True 才算数
```

## 图 5 · 怎么加入训练

```
  data/lerobot_tasks/            ← 本地 230 生成（--lerobot）
    meta/{info,episodes,tasks}.jsonl
    data/chunk-000/episode_*.parquet   (observation.state 6 或 7 维, action 6 维, task_index)
    videos/chunk-000/{cam_high,cam_left_wrist,cam_right_wrist}/episode_*.mp4
        │
        │  scp -P <port> -r → 云 5090
        ▼
  /root/autodl-tmp/sla/data/ours_tasks/
        │
        ▼  新配置（复制 train_ours 改 3 处：name / repo_id / asset_id）
  external_config/train_ours_task.py
     · 底座 SLA_base/params（LoRA：gemma_2b_lora + gemma_300m_lora，freeze_filter 同源）
     · horizon 50 不动（改了 action head 形状，底座权重加载不上）
     · batch 8 / 10k 步 / cosine lr / save 5k
        │
        ▼
  ckpt/train_ours_task/task1/{5000,9999}  ──  8.9 GB/档
```

## 图 6 · 推理怎么用

```
  ┌─────────────┐   instruction（英文，来自任务模板）
  │ 上层/操作员  │──"put the red block on the left side of the green block"──┐
  └─────────────┘                                                            │
  ┌─────────────┐   3 路 224×224 uint8                                        ▼
  │ D435i 外视角 │──────────────┬──────────────────────────▶ ┌───────────────────────┐
  │ 腕部相机     │──────────────┤                            │ serve_policy :18000    │
  │ 深度编码图   │──────────────┘                            │ SLA_base+LoRA task1    │
  │ state 6 维   │──关节+夹爪脉冲/1000──────────────────────▶ │ 150 ms → (50,6) 动作块 │
  └─────────────┘                                            └───────────┬───────────┘
                                                                          │ chunk=2 执行
  ┌───────────────────────────────────────────────────────────────────────▼──────────┐
  │ run_v2.py：反归一化 → 脉冲 → 6 道护栏 → 下发 → 闭爪/张爪 → 结果记 result.json      │
  └──────────────────────────────────────────────────────────────────────────────────┘

  注意：① 指令必须与训练模板同族（换措辞可以，换结构不行——lang1 已证条件易失接地）
       ② 首帧有 compile 预热（~11s 加载 + 首次推理慢），先 warm-up 再进闭环
       ③ chunk 前缀执行 K 步再重规划，K∈{8,16,24} 扫描比重训便宜
```

## 图 7 · 数据管线与存储位置

```
  diffusion_grasp/data/
  ├── collect/<YYYYMMDD>/            ← 原始采集（21 脚本产出）
  │     ├── episodes/<stamp>/        ← 合格（label success=True）
  │     │     ├── frames/000.jpg, 000_ext.jpg, 000_depth_rgb.png
  │     │     ├── steps.jsonl        ← 每步：axes, features(u,v,w), close, next_tag
  │     │     └── label.json         ← success / id1_closed / moves
  │     └── rejected/<stamp>/        ← 失败集（保留，不删；可做失败分析）
  │
  ├── episodes/<id>/                 ← 合并后的训练集（build_dataset.py 产出）
  │     ├── steps.jsonl, frames/, labels
  │     ├── annotation.json          ← 本专题新增：phases + target_xy + instruction
  │     └── index.csv                ← 全局索引（object/success/start_u/net_id*）
  └── task_annotation_report.csv     ← 验收报表（逐集合格/原因）

  general_vla/data/
  ├── task_batches/<task>_<ts>.json  ← 每批采集元数据（task/A/B/started_at）
  ├── task_map.json                  ← 本批 episode_id → task 映射
  └── lerobot_tasks/                 ← 训练用 LeRobot 数据集（--lerobot 产出）

  云 /root/autodl-tmp/sla/
  ├── data/ours_tasks/               ← 上传后的 LeRobot
  ├── assets/ours_tasks/norm_stats.json
  └── ckpt/train_ours_task/<exp>/<step>/
```

## 图 8 · 旧 857 集怎么合并使用

```
   旧 857 集（grasp，止于 lift）        新任务集（place/push/stack/handover）
   ─────────────────────────           ──────────────────────────────────
   无 annotation.json                    有 annotation.json（task 字段）
            │                                        │
            └────────────┬───────────────────────────┘
                         ▼
        relabel_tasks.py：缺 annotation 的集 → 默认任务串
                          'grasp the object on the table'
                         ▼
        tasks.jsonl 里并存两类任务：grasp + 4~5 个新任务
                         ▼
        混采比例（防止学新忘旧）：
           grasp : 新任务 ≈ 3 : 7   ← 用 to_lerobot 的 --ids-file 重复列出 grasp 集实现
                                     （同 id 出现多次 = 过采样，脚本已支持 --duplicate-ids）
                         ▼
        训练时 prompt_from_task=True：每集读自己的任务串，grasp 集读通用句
```

**为什么能合并**：动作空间完全一致（6 维：ID2/3/4/5/6 + ID1，脉冲/1000，前 5 维 delta、夹爪绝对），
观测三路一致（外视角 / 腕 / 深度编码），所以只是「多了一类任务串 + 更长的轨迹段」，不需要改模型结构。

## 采集顺序建议

1. **先 T1 `place_side` 10 集**跑通全链路（验证 annotate 能判出 release、验收门会拦不合格）
2. T1 补到 40 → T2 20 → T4 20 → T3 20 → T5 20
3. 每批采完立刻 `22_build_task_dataset.sh <map> `，看 `task_annotation_report.csv` 的失败原因（多为「没张开爪」或「横移<15mm」）
4. 五个任务都过验收门（≥35 集/任务）再上云训练
