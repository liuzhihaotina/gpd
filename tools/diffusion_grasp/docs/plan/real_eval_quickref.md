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
