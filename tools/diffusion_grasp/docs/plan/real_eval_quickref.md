# 真机评测 速查（命令为主）

## 0. 前置

```bash
cd /ws/tools/diffusion_grasp
./scripts/tunnel.sh                      # 隧道
python3 scripts/health.py                # 三项 ok 才继续
```

## 1. 切模型

```bash
./scripts/serve_ours4.sh ours6/24999     # <exp>/<step>；自动停旧、开隧道、写 served_model
```

## 2. 摆位（看 u/v，不动机械臂）

```bash
python3 scripts/where_am_i.py --object green_block_30mm --target 185,125
```

±25 px 即合格。固定点：

| 物体 | 点 1 | 点 2 | 点 3 |
|---|---|---|---|
| 红木块 / 绿木块 | 185,125 | 343,125 | 343,332 |
| 蓝长方体 / 红圆柱 | 185,125 | 343,228 | 501,332 |

## 2b. 9 点固定摆位（推荐用于版本对比）

```bash
./scripts/eval_9points.sh red_block_30mm            # 9 集，每点 1 集
./scripts/eval_9points.sh red_block_30mm --repeat 2 # 18 集，分辨率更高
```

顺序固定、目标点固定（185/343/501 × 125/228/332），跑完自动出汇总表。

## 3. 跑评测

```bash
FIX=none ./scripts/validate_round.sh green_block_30mm 3
```

- 开跑自动：模型版本 → health → D435i 自检 → 逐集
- 每集只回答一次 `抬升后木块跟着起来了吗 y/n`
- 物体自动放回原位，下一集只需挪到下一个点

其他开关：

```bash
CHUNK=1 FIX=none ./scripts/validate_round.sh <obj> 3    # 步子更小
FIX=close ./scripts/validate_round.sh <obj> 3           # 开闭爪校正（A/B 用）
```

## 4. 出表

```bash
python3 scripts/eval_round_report.py --since 20261119 --write
```

输出：逐集 ID1 / 闭爪 z / 步数 / x-z 偏差 + 按物体汇总。存档 `data/validation/summary_<时间>.md`。

## 5. 成功的集转离线评测集

```bash
python3 scripts/promote_run.py --run data/real_runs/v2_20261119_130806
```

拒绝：不成功 / 缺 D435i 帧 / 步数<5 / 已在训练集。

## 6. 离线冒烟（训练完先跑，2 分钟）

```bash
python3 sla_integration/eval_ours.py --ckpt <ckpt> --data data/eval_episodes --all
```

误差比上一版涨 30% 以上 → 先别上真机。

## 7. 看日志时认这几行

```text
→ 计划的闭爪位形在第 N 步（指尖 z XX mm）：先去那里再闭
   到位检查：差 NN pulse，指尖 z ZZ mm
示范工具点 x ... z ... ｜ 当前 ... ｜ 差 ... / ...
!! 空夹（ID1 到 ... 没碰到东西）→ 张开再 往前伸/往回收 ID4 ...
```

判据：`指尖 z` 20–40 mm 干净；<15 mm 记「蹭桌」；闭爪 ID1 500–525。

## 8. 记录位置

```text
data/served_model.txt                 当前模型
data/validation/summary_*.md          每轮汇总
data/eval_episodes/index.csv          离线评测集（213 集，source=eval）
data/real_runs/v2_*/                  原始 run（帧 + steps + result）
```

## 谁决定什么（当前默认，2026-11-21 核对）

### 模型自己决定（脚本不干预）

| 内容 |
|---|
| 每步往哪动、动多少（Δ1–Δ6） |
| 什么时候闭爪（计划里 ID1 开始上升的那一步） |
| 闭爪时的位形（计划里那一步的 ID3/ID4/ID5/ID6） |

### 脚本决定（执行层，不是策略）

| 项目 | 当前值 | 作用 |
|---|---|---|
| `--chunk` | 2（validate_round 默认） | 每轮执行计划前 2 步，再重新推理 |
| `--accum-min` | 16 | 小于死区的命令攒到 16 pulse 才发 |
| `--id5-step` / `--id3-step` | 50 / 50 | 单步幅度上限 |
| `CAP['4']` | 30 | ID4 单步上限 |
| `ENVELOPE` / `ID1_RANGE` | 标定值 | 舵机物理上下限 |
| `move_to` tolerance | 8（ID1 16） | “到位”的判定 |
| 计划路径 | 走到 `plan[闭爪步−1]` | 把模型意图走完再闭爪 |
| `--close-gap-max` | 10 pulse（8 mm） | 离计划位形够近才闭爪；不够就再靠近，最多 3 次 |
| 空夹重试 | 3 次 | 张开 → 按工具点差微调 → 再闭 |
| 抬升 / 放回 / 回 HOME | 固定序列 | 收尾 |
| 接触判定 | ID1 推进 <10 pulse | 硬件无力反馈 |
| `--z-min-mm` | 10（开） | 接近中预测指尖 <10 mm 就抬 ID5 |
| 总线静默 / HOME 校验 | 开 | 安全中止 |

### 保护类（默认关，需要时手动开）

| 参数 | 默认 | 作用 |
|---|---|---|
| `--id3-clamp` | 关 | ID3 限制在示范范围（红木块 94–255） |
| `--close-z-min-mm` | 0 | 闭爪前若指尖太低先抬 |
| `FIX=close` | 关 | 闭爪前走到示范位形 |
| `FIX=all` | 关 | 上述 + 视觉伺服（老方案，实测有负作用） |

### 两处脚本替模型做的判断（已知边界）

```text
1) 闭爪时机：模型给 50 步计划，“第几步开始闭”由脚本读计划得出
2) 闭爪位置：脚本先走到 plan[闭爪步−1] 并确认差 ≤10 pulse 才闭
```

**边界原则**：模型的输出是唯一目标来源，脚本只保证「单步不跳、走到位、走不动就停、闭空重试」。
不发明位置、不限制姿态（除非显式打开上面的保护开关）。

## 9. 推理端动作块混合（A/B 用，默认关）

```bash
BLEND=4 ./scripts/validate_round.sh red_block_30mm 6          # tau 默认 1.0
BLEND=4 BLEND_TAU=0.5 ./scripts/validate_round.sh red_block_30mm 6
```

作用：把最近 N 次推理对**同一时刻**的预测按 `w = exp(-age/tau)` 加权平均。
模型每次只执行前 1-2 步，剩下的 48 步被丢掉；混合让后续时刻用上历史预测，抑制单次抖动。
文献：同一 checkpoint 仅改推理端，成功率 76% → 93%（Dream Machines 2026-09）。

安全约定：

```text
闭爪决定 / 人手输入目标 时自动清空历史（不跨闭爪平均）
ID1 仍只取新预测的第一步，混合只作用于位形轴 2-6
```

自检：

```bash
python3 scripts/test_blend.py     # 无偏、斜坡保持、突变被抑制、clear 生效
```

## 10. 混合参数对照表（BLEND / BLEND_TAU）

权重 `w(age) = exp(-age / tau)`，取整后按“最新那一票占多少”读：

| tau | age0 | age1 | age2 | age3 | age4 | 最新占比 | 前两票占 | 等效票数* |
|---|---|---|---|---|---|---|---|---|
| 0.2 | 1.000 | 0.007 | 0.000 | 0.000 | 0.000 | 99% | 100% | 1.01 |
| 0.3 | 1.000 | 0.036 | 0.001 | 0.000 | 0.000 | 96% | 100% | 1.07 |
| 0.5 | 1.000 | 0.135 | 0.018 | 0.002 | 0.000 | 86% | 98% | 1.31 |
| **0.6** | 1.000 | 0.189 | 0.036 | 0.007 | 0.001 | **81%** | 96% | 1.47 |
| 0.8 | 1.000 | 0.287 | 0.082 | 0.024 | 0.007 | 71% | 92% | 1.80 |
| **1.0**（默认） | 1.000 | 0.368 | 0.135 | 0.050 | 0.018 | **63%** | 87% | 2.15 |
| 1.5 | 1.000 | 0.513 | 0.264 | 0.135 | 0.069 | 50% | 75% | 3.00 |
| 2.0 | 1.000 | 0.607 | 0.368 | 0.223 | 0.135 | 41% | 67% | 3.70 |
| 3.0 | 1.000 | 0.717 | 0.513 | 0.368 | 0.264 | 33% | 56% | 4.61 |

\*等效票数 = (Σw)² / Σw²，即“实际相当于几张等权票”。

`BLEND=N` 只是把 age ≥ N 的票删掉（权重不变，分母变小）：

| 参数 | 最新占比 | 等效票数 |
|---|---|---|
| tau 0.6, BLEND 2 | 84% | 1.36 |
| tau 0.6, BLEND 4 | 81% | 1.46 |
| tau 1.0, BLEND 2 | 73% | 1.65 |
| tau 1.0, BLEND 4 | 64% | 2.09 |

## 11. 怎么选

```text
要几乎不改动作（只去噪）    BLEND=2  BLEND_TAU=0.5   （等效 1.3 票）
当前默认、真机 4/6→6/6      BLEND=4  BLEND_TAU=1.0   （等效 2.1 票）
动作发飘、追不上            BLEND=2  BLEND_TAU=0.6   （等效 1.5 票）
不要用                      tau ≥ 2 或 BLEND ≥ 8     （等效 3.7+ 票，明显滞后）
```

## 12. 测物体高度（D435i，免颜色）

```bash
python3 scripts/measure_height.py --color green --frames 5      # 用实测颜色预设
python3 scripts/measure_height.py --fg --frames 5               # 完全免颜色（深度前景）
python3 scripts/measure_height.py --color orange --calibrate --known-mm 45 --label orange_45
```

```bash
python3 scripts/align_probe.py --save /tmp/align.jpg     # 物体 vs 夹爪 横向偏差（同一幅图，免标定）
```

做法：物体掩码内取中位深度作 d_obj；桌面 = 只保留 `d_obj+5mm ~ d_obj+60mm` 的像素
（杀掉更近的夹爪与更远的背景）再取中位；高度 = 桌面 − 物体。
6 帧稳定性 σ 0.1–1.0 mm；系统偏差 `bias = 27.0·d − 5.6`（mm，d 单位为米），
已在 `data/height_calibration.json`（两个 30 mm 块点）。

颜色掩码小于 800 px 时自动退回深度前景（夹爪遮挡时常见）。

**标定纪律**（踩过坑）：

```bash
--save-overlay /tmp/h.jpg     # 标定前先看一眼：绿=物体面，红=桌面带，确认测的是那个物体
--drop-label red_30_B         # 标错了就删，别留着污染拟合
--force                       # 确实要写一个"离谱"的点时才用
```

写入时会自动拒绝偏差与已有点中位差 > 8 mm 的点（常见原因：物体被夹爪挡、`--known-mm` 写错）。
拟合不足 3 点或直线不比常数好时，自动退回常数偏差。
输出里的"建议闭爪高度 = max(6, 0.35·h)"只是参考，最终仍由模型计划决定。

## 13. align_probe 的边界

```text
物体   = 深度前景（101 px 背景窗，排除暗色机械臂）—— 红木块实测稳定
夹爪尖 = 左侧最暗块的"最低像素"        —— 粗糙，误差约 ±30 mm
换算   = px × 深度 / fx                —— fx 来自 camera_info，不需手眼标定
```

只当"大概对没对上"用；精细对准仍看腕部图的 u/v（394/338）。
