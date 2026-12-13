# Kairos 前置判定：ours20a 新物体 OOD 真机成功率

2026-12-13。目的：决定要不要花 ¥700–1100 + 1–3 天编译风险抬 Kairos 14B。判据只用真机成功率（离线只作冒烟）。

## 判据（先定死，跑完不挪）
对比基线：ours20a 已教学物体难点列真机 **4/6 = 67%**（2026-12-03，n=6/臂，各臂不可区分 p≈0.57）。

| 结果 | 结论 |
|---|---|
| OOD 成功率 ≈ 基线（差 <10pp） | **瓶颈在数据不在底座** → 不投 Kairos，钱花在采集 |
| OOD 成功率 明显更低（差 >20pp） | 底座确实卡住新物体 → 才走 Kairos G0–G5 |
| 10–20pp | 灰区，结合采集成本与时间预算再议 |

## 协议
- 物体：**3 个非训练类**（训练 17 类见 `data/close_hints.json` 与 857 集 meta）
- 每物体 **20 集**，共 60 集；位置按 上排中(u343 v125) → 中排中(u343 v228) → 下排中(u343 v332) 轮换（物体是唯一变量）
- prompt 固定 `grasp the object on the table`（ours20a 只认这个；lang1 已证明语言条件化无效）
- 策略口径与既有评测一致：纯策略 `FIX=none`、`CHUNK=2`、`BLEND=4`、`DEPTH_SLOT=depth`、`--z-min-mm 10`、跳过预闭爪修正与像素伺服
- 失败不改摆位、不重试：「连续失败也不停跑」（12-03 用户口径），Ops 可 Ctrl-C 跳过当前集

## 运行
```bash
# 1) 本机教师服务（已实测可用：加载 11s，稳态 ~154ms）
bash src/command/19_serve_local_teacher.sh          # :18000

# 2) 另开终端跑前置（name:color:height_mm；color ∈ blue/green/navy/orange/purple/red/yellow）
bash src/command/20_ood_precheck.sh "pink_hose:purple:18" "obj_b:yellow:22" "obj_c:red:30"
```
产出 `diffusion_grasp/data/validation/ood_<ts>.csv` + `.log`，末尾自动打印每物体成功率与判据。

时间：单集约 175 s → 60 集约 **2.9 h**。

## 背景证据（不能直接当结论）
11-22–11-24 已有一批 `any_new_object` 真机记录（`data/real_runs`）：**11 成功 / 1 失败 / 21 未判定**。
- 但当时服务模型是 **ours6/24999 与 ours9/29999**，不是 ours20a；
- 未判定集多（操作员未答/中断），12 集判定的样本量不足；
- 「新物体」未逐集记录名称与高度（只有 object_height_mm=12.0 cli）。

倾向：teacher 对新物体本来就能抓，OOD 差距可能 <10pp → 大概率**不投 Kairos**。本次 60 集是把这条从「倾向」变成「判据」。

## 与 lang1 的关系
lang1（语言条件化）已判负，本前置与它无关：验的是「底座能否抓没见过的物体」，不是「语言能否区分物体」。

## 安全
- 用户执行、人工在场；每集回车放行，Ctrl-C 只跳当前集。
- 现有 6 道护栏不变（舵机包络、单步 delta、ID5 地板、FK 指尖 z≥12mm、限速、门停止）。
- 失败集不改摆位凑成功率（用户立场：块的位置不该由人挪动迁就机器人）。
