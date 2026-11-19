# 固定评测集（2026-11-19）

目的：每轮迭代不再临时想「测几集、放哪、看什么」，而是**同一批摆位、同一顺序、同一判据**，
跑完一条命令出对比表。这样模型版本之间可比，也不用每次现场盯着编数字。

## 判据（每集）

| 项 | 合格 |
|---|---|
| 起点 u/v | 与目标点差 ≤ ±25 px（脚本会打印偏差） |
| 结果 | success=true（抬升后木块跟着起来） |
| 闭爪 ID1 | 30 mm 方块/圆柱 500–525；>540 视为夹边/夹空 |
| 闭爪前指尖 z | 15–40 mm；<15 mm 记为「蹭桌」 |
| 步数 | ≤ 12（超过说明模型在原地打转） |

**每个物体的判据门槛**：5 集里 ≥4 集合格算通过；≥2 集蹭桌也算不通过。

## 固定摆位（九宫格代表点，u/v 为画面坐标）

由 `data/episodes` 的实际覆盖算出，每格中间那个点，括号里是现有集数。

### 红木块 30 mm

```text
第 1 行（远）   u185 v125 (4)   u343 v125 (12)   u501 v125 (5)
第 2 行（中）   u185 v228 (10)  u343 v228 (44)   u501 v228 (4)
第 3 行（近）   u185 v332 (5)   u343 v332 (43)   u501 v332 (5)
```

标准轮次用 6 点：**上排 3 个 + 下排 3 个**（跳过最密的中排，避免刷同一格）；
想加难度就用中排。

### 绿木块 30 mm

```text
第 1 行  u185 v125 (6)   u343 v125 (6)   u501 v125 (5)
第 2 行  u185 v228 (9)   u343 v228 (7)   u501 v228 (6)
第 3 行  u185 v332 (6)   u343 v332 (5)   u501 v332 (5)
```

### 蓝长方体 30 mm

```text
第 1 行  u185 v125 (7)   u343 v125 (11)  u501 v125 (7)
第 2 行  u185 v228 (4)   u343 v228 (7)   u501 v228 (7)
第 3 行  u185 v332 (0)   u343 v332 (5)   u501 v332 (6)
```

左下角（u185 v332）没有数据，验证时若失败属覆盖缺口，不算回归。

### 红圆柱 30 mm

```text
第 1 行  u185 v125 (9)   u343 v125 (8)   u501 v125 (1)
第 2 行  u185 v228 (5)   u343 v228 (7)   u501 v228 (6)
第 3 行  u185 v332 (4)   u343 v332 (3)   u501 v332 (5)
```

## 每轮怎么跑

```bash
# 0) 切模型（会自动记录到 data/served_model.txt，写进每一集的结果）
./scripts/serve_ours4.sh ours6/24999

# 1) 摆物体：让检测出的 u/v 靠近目标点（±25 px 内即可）
python3 scripts/precheck_placement.py --object red_block_30mm --prompt "a red block"

# 2) 固定顺序跑（先上排再下排）
FIX=none ./scripts/validate_round.sh red_block_30mm 5

# 3) 出对比表 + 存档
python3 scripts/eval_round_report.py --since 20261119 --write
```

## 真机成功的集直接转成离线评测集

评测跑成功的那些 run 本身就是最好的评测数据：同相机、同参数、模型真的驱动了机械臂，
而且**永远不会进训练集**（`data/real_runs/` 不在 `build_dataset` 的输入里）。

```bash
python3 scripts/promote_run.py --run data/real_runs/v2_20261119_130806
```

拒绝的条件（防止把无效数据塞进评测集）：

```text
success != True 或 outcome != close   → 失败集不要
任何一步缺 D435i 帧                   → cam_high 会变黑槽
步数 < 5                              → 不构成一集
该 run 已在训练集里                   → 数据泄漏
```

产物：

```text
data/eval_episodes/<run id>/{frames/,steps.jsonl,meta.json,label.json}
data/eval_episodes/index.csv          （source=eval）
```

离线评测时用它：

```bash
python3 sla_integration/eval_ours.py --ckpt <ckpt> --data data/eval_episodes --all
```

`--all` 是必须的：这个集没有 train/holdout 之分，全部都要评估。

这样离线集就从「回放示范」变成「回放真机自己跑过的成功轨迹」，
更接近部署条件，而且每轮真机评测都会自动扩这个集。

## 三套集的分工

| 集 | 内容 | 花多久 | 用途 |
|---|---|---|---|
| `data/eval_offline.txt` | 12 集双视角（红/绿/蓝/圆柱各 3） | 2 分钟 | 冒烟：误差涨 30% 就别上机 |
| 真机快速回归 | 6 集（红 3 + 绿 3，固定摆位） | 约 18 分钟（实测 175 s/集） | 每版必跑 |
| 真机完整 | 12 集（4 物体各 3） | 约 35 分钟 | 定版前 |

离线那 12 集**都在训练集里**，所以它衡量的是「有没有训坏」，不是泛化；
真要泛化判据就得把它们从训练里拿掉，代价是 12/577 的数据——现阶段不值。

## 版本对比

`eval_round_report.py` 按物体汇总：成功率、闭爪 z 中位、z<15 的集数、平均步数，
表格里带 `served_model`（从 `data/served_model.txt` 传入）。两轮之间只比这张表。

```text
版本 A（ours5）: 红木块 5/5, z 中位 22, z<15 两集, 平均 8.1 步
版本 B（ours6）: 红木块 5/5, z 中位 26, z<15 一集, 平均 7.4 步
```

## 为什么不做离线评测当主判据

历史上离线指标与真机结果多次不一致（v6 离线越训越差、真机反而可用），
所以离线只做**冒烟/回归警戒**：训练完先跑 `sla_integration/eval_ours.py`，
如果位形误差比上一版大 30% 以上，先别上真机。

## 记录约定

```text
data/validation/summary_<时间戳>.md     每轮汇总（eval_round_report --write）
data/served_model.txt                  当前服务模型，run_v2 读它写进 result.json
```
