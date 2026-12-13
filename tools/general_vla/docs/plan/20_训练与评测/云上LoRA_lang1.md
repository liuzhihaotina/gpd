# 云上 LoRA：SLA_base + 语言多样（lang1）

2026-12-12 启动。实例 ssh -p 10423 root@connect.bjb2.seetacloud.com（5090 32GB，驱动 580.105，autodl-tmp 余 37G）。

## 决策与依据
- 用户拍板：**SLA_base + 语言多样 LoRA**（非官方 pi05_base 线）。理由：与 ours20a 同底座，单变量隔离「任务条件」假设；云上 SLA_base 12G 已有。
- 关键发现：ours_lerobot（743 训练集）**total_tasks=1**，857 集全同一 prompt——直接 LoRA 只会再训一个 ours20a，学不到语言条件。这是 12-04「任务条件瓶颈」的数据根源。
- 底座谱系：pi05_base（PI 官方）→ SLA 持续预训练（haofuly）→ SLA_base → +857 LoRA = ours20a。general_vla P0–P3 零样本评测走的是官方 pi05_droid/pi05_base 线，与 SLA 线无关。

## 数据：ours_lerobot_lang（build_lang_dataset.py）
- 743 集不变（动作/图像不动，单变量=任务字符串）。
- episode_index→episode_id 映射：(长度, 全轨迹 state) 精确匹配（首帧匹配会撞 home 同 pose；743 全唯一）。
- 17 物体（meta.json index.object，human 标注）→ 物体名 + 7 种措辞模板，sha256(id) 确定性分配；20% 保留通用 prompt。
- **66 集（11-25 manual/DAgger）无 meta.json 物体标注，不猜，保留通用 prompt**（实际通用占比 25%）。
- 结果：101 个唯一任务，每物体 6–8 种措辞（black_yarn 仅 1 集→1 种，数据限制）。
- 改写 meta/tasks.jsonl + episodes.jsonl + 743 parquet task_index 列，抽样校验过。

## norm_stats 口径（单变量优先）
- 重算 ours_lang 与旧 ours 统计**不一致**（max abs diff 0.036，rel 2–9%）→ 旧 ours 统计来源版本待考。
- 对照实验单变量优先：**沿用 assets/ours（ours20a 同款）**，asset_id="ours"。重算值留存 assets/ours_lang 备查。
- 首次启动误用 ours_lang，发现后停训、ckpt 改名 lang1_abort_normstats、改配置重启（防误用旧产物）。

## 训练配置（train_ours_lang.py，配方与 train_ours 完全一致）
- LoRA gemma_2b_lora + gemma_300m_lora，freeze_filter 同源（错则 3.35B 全训→32GB OOM）。
- horizon 50 不动（改则 action head  reshape，SLA_base 权重加载不上）。
- weight_loader SLA_base/params；batch 8；SLA_STEPS=10000；save 5000；cosine lr；state_dropout 0.25。
- 启动：run_lang.sh（setsid nohup，日志 logs/lang1_*.log，ckpt train_ours_lang/lang1）。
- 实测：1.0 it/s，ETA ~2.7h，显存 30.1/32GB，step0 loss 0.083。

## 验收（训完后）
1. 离线：holdout 同口径 MAE vs ours20a 8.3（应≈，任务字符串不影响动作精度量级）。
2. **语言条件判据（本实验核心）**：同物体换措辞指令输出稳定；物体名指令区分正确（离线可测：不同物体名 prompt 下动作差异方向）。
3. 真机（用户执行）：换措辞成功率不掉 + 抓对物体；新物体零示教 vs w128 学生（显著高于才算兑现）。
4. 若换措辞/换子任务粒度失灵 → 触发 Kairos 升级项（见下）。

## Kairos 触发条件（回答「什么时候抬上来」）
- **现在不抬**。本轮 lang1 就是判定实验；Kairos 需量化+重编译+~¥1000 后训练，未经对比不投入（立项结论）。
- 触发 gate：lang1 训完评测后，**换措辞/换子任务粒度指令失灵**（措辞鲁棒性掉、组合指令无法执行）→ 启动 Kairos 对比。
- 最便宜前置判定（12-10 口径）：现有 teacher 新物体 20 trials×3 物体量 OOD 差距，<10pp 别花 ¥1000，>20pp 才值得走 G0–G5。
- Kairos 路径（触发后）：G0 定性 → G1 租 1×A100-80G 复现基线 → G2 857 转 LeRobot v2.x+stats+latents → G3 8×A800 后训练 ~12h（¥700–1100）→ G4 5070Ti 量化部署（文本编码器缓存卸载+DiT W8）→ G5 真机 A/B。编译风险 1–3 天（torch2.6+cu126 四件套 sm_120 重编）。
