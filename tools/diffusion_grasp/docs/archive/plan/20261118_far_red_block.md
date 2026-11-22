# 红木块远处补数据（2026-11-18）

## 为什么要采

红木块 111 集示范里，**只有 13 集在 v<200（远处）**，98 集挤在 v>200。模型在远处靠外推：

| 运行 | u | v | 闭爪 ID3 | 指尖 z | 结果 |
|---|---|---|---|---|---|
| 11:00 | 395 | 214 | 234 | 15.6 mm | OK |
| 11:20 | 417 | 246 | 274 | 30.0 mm | OK |
| 11:23 | 304 | 270 | 236 | 26.3 mm | OK |
| **11:25** | 396 | **130** | **308** | **4.0 mm** | 压桌（仍抓成功） |

示范在 v60-140 的闭爪是 ID3 中位 183、指尖 z 中位 31.6 mm。模型给 308 / 4 mm，比所有示范都低
（全部 408 个示范闭爪点最低 11.6 mm，红木块最低 16.0 mm），属于外推，不是数据坏。

目标：**v 100–200 补 15 集**，让模型见到「远处 + 手腕 180–220 + 指尖 25–35 mm」的组合。

## 命令

```bash
# 0) 采前看覆盖（不用机械臂）
python3 scripts/coverage_report.py --object red_block_30mm --quiet \
    --need-v 100-200 --need-n 28

# 1) 采集（v 100-200 摆位）
NEED_V=100-200 ./scripts/collect_ext.sh red_block_30mm 15
```

`--need-n 28` = 现有 13 集 + 本次 15 集。每集开头会打印：

```text
red_block_30mm  120 集   单元格 = 已有/目标
                u106-264     u264-422     u422-580
   v74-177        4/4 OK      10/4 OK        2/4 差2
  v177-280        9/4 OK      41/4 OK        3/4 差1
  v280-383         2/4 差2     43/4 OK       4/4 OK
   本次目标 v100-200：已有 13 集，还差 15 集
```

启动时 run_v2 还会打印这一集落在哪格：

```text
位置：第 1 行（v74-177）× 第 2 列（u264-422）  该格 10/4
```

**第 1 行就是远处**，本次每集都要落在第 1 行（v 74–177）。

## 每集怎么纠正

模型压腕时手动输入：

```text
3=200 4=760        ← 把腕抬回来，同时保证够得着
```

判断标准（这集算不算“需要的数据”）：

| 看什么 | 合格 |
|---|---|
| 起点 v | 100–200（第 1 行） |
| 闭爪前 ID3 | ≤ 260（示范中位 183） |
| 闭爪 ID1 | 500–540 |
| 抬升后是否跟着起 | y |

三项都对，这集就是有用的；否则按 `n` 丢弃或继续纠正。

## 采完

```bash
python3 scripts/coverage_report.py --object red_block_30mm --quiet --need-v 100-200 --need-n 28
python3 scripts/check_ext_coverage.py --since 20261118
python3 scripts/build_dataset.py
```

然后重建拟合（这会更新参考工具点和 ID3 范围）：

```bash
python3 scripts/fit_close_toolpoint.py --write
python3 scripts/build_close_hints.py
```

## 训练

```bash
ssh -p 14354 root@connect.bjb2.seetacloud.com
cd /root/sla/SLA
cp -a /root/autodl-tmp/sla/ckpt/train_ours/ours5/19999 /root/autodl-tmp/sla/ckpt/train_ours/ours6/
echo train_ours-ours6 > /root/autodl-tmp/sla/ckpt/train_ours/ours6/wandb_id.txt
# 停 serve 后：
PYTHONPATH=src SLA_STEPS=25000 /root/autodl-tmp/sla/venv/bin/python scripts/train.py \
    train_ours --exp_name ours6 --resume
```

上传新集与转换 LeRobot 的步骤同 `20261118_green_data_ours5.md`（tar 增量 + `to_lerobot.py --overwrite`）。

## 验收

v 100–160 跑 5 集（不加任何保护参数）：

```bash
FIX=none ./scripts/validate_round.sh red_block_30mm 5
```

判据：闭爪 ID3 ≤ 260、指尖 z ≥ 20 mm、成功 ≥ 4/5。

## 2026-11-19 验证与执行层修复

ours6/24999 真机：红木块 **10/10 成功**（5 集 v 156-205、5 集 v 100-130），绿木块前一轮 5/5。

闭爪指尖 z（FK）：最低 10、中位 22、最高 43 mm；示范是 16 / 31.6 / 43。仍偏低约 10 mm，
5/10 集指尖低于 18 mm，即手指下缘蹭到桌面。

### 根因：执行器追不上自己计划的闭爪步

离线复现（10:03，v=107 的状态）：

| 位形 | ID3 | ID5 | FK 指尖 z |
|---|---|---|---|
| 当时实际 | 260 | 332 | **33.9 mm** |
| 计划第 4 步（模型想闭的地方） | 283 | 300 | **24.0 mm** |
| 实际闭爪 | 301 | 288 | **9.5 mm** |

模型把「闭爪」放在计划的第 3–6 步，而 `--chunk 2` 每轮只执行前两步并重新规划，
于是每轮都在「还在下降」的两步里打转，闭爪步永远走不到；最后靠死区累积把 ID1 顶上去，
此时已比自己的计划低 15 mm。

修法（`30136b7` + `e256f83` + `fdf8701`）：

1. 扫描**整个计划**找闭爪步 j_close，若计划闭爪位形的指尖 z 在 15–42 mm 内
2. 该位形**一步可达**（ID3/ID4/ID5 都在单步上限内）才走过去；否则只靠近、不闭爪
3. 走到后**复核**：差 ≤25 pulse 才闭爪，否则继续接近
4. 闭爪后刷新位形再打印（此前会打印闭爪前的旧 z，虚高 36 mm）

回放当天 8 集：触发点全部落在 z 23–39 mm，与示范一致。

### 仍存在的 10 mm 偏差

三个来源各贡献几毫米：模型计划本身比示范低 5–15 mm、舵机死区 12 脉、FK 指尖 z 有 ±10 mm
系统误差（桌面三点标定当年差 22–29 mm）。**未加任何限位/保护**，按用户要求由策略与数据解决。

### 2026-11-19 11:25 底座被人为提高

用户为避免舵机损耗，手动把机械臂底座抬高了一点。此后采集的数据与新底座一致，
与 11-19 之前的数据在关节高度上不可直接比较。
