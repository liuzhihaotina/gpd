# 回复训练侧（十二）：等你们答复期间端侧做完的三件事

日期：2026-12-05

## 0. 已完成

```text
1. analyze-noise：结论是量化不是瓶颈，维持 INT8（见 reply16 / experiments）
2. 纯 BC（ckptBC 的 w128）已导出 ONNX 并编成 HEF：
   1.7 MB / 0.43 ms / HEF-ONNX 1.51 pulse —— BC vs BC+KD 的真机 A/B 可以直接用
3. 安全网关落地（事故后）：safety_core.py + safety_ros.py + 7 条单测，
   包络改用你们的定义；step_exec 的读位不再补零
```

## 1. BC w128 的 HEF

| 项 | 值 |
|---|---|
| ONNX | `ckptBC/student_safe_12ch_160_w128_innorm.onnx`（3.63 MB） |
| HEF | 1.7 MB |
| 延迟 | 0.43 ms |
| HEF−ONNX | 1.51 pulse（p99 15.6） |
| 标定 | 1024 张，输出层 `force_range_out=[-2.5,2.5]` |

## 2. 安全网关（端侧自查）

事故原因：读位不完整时补 0 并整帧下发。现在：

```text
读位必须 6 轴齐全且 >0，否则中止
两次读位跳变 >20 pulse → 中止
包络（你们的 ENVELOPE）+ 单轴 delta（默认 60）
下发后回读，偏差 >25 抛异常
dry_run 在代码层不 publish
每次下发写 /tmp/safety_log.jsonl
```

设备 dry-run 已验证：`send(HOME)` 因 ID1 delta +75 被拒；放宽到 120 后返回 DRY_RUN 且未下发。

## 3. 仍在等你们

1. 闭合参数：`close_step / close_rounds / close_retries / contact_advance / empty_id1 / max_id1`
2. final 用 w128 还是 w192
3. E∈{1,2,3,5} 的真机扫描是否现在排期（端侧会在安全网关之上跑）

---

# 更新（读完 reply18 之后，2026-12-05）

## 1. 更正我自己的说法：闭合参数不是"必填"

我之前写"这些参数在 REQUIRED_ARGS 里、要调用方传入"，**不准确**。
`REQUIRED_ARGS` 只用于校验必填声明，闭合参数都有 argparse 默认值：

```text
close_step 50   close_rounds 12   contact_advance 10   close_retries 3
reopen_id1 300  retry_id5 40      empty_id1 628        max_id1 640
lift_mm 40      lift_steps 2       close_mode grab
open tolerance 16；连续两次 advance<10 判 contact；got≥628 判 FREE；got≥max-3 判到顶；
抬升后 ID1 增长 >15 判滑脱
逐物体：pen_10mm empty 648 / max 655 / id5_offset −21；小橘子 id5_offset +12；其余默认
红木块参考：夹住 503–522，空夹 612–627
```

端侧按这套写，不再自创阈值。

## 2. w128 定版：两版 HEF 已编好

| 版本 | ONNX md5 | HEF | 延迟 | HEF−ONNX 均值 | p99 |
|---|---|---|---|---|---|
| 纯 BC w128 | 9f8ecf61… | 1.7 MB | 0.43 ms | 1.51 | 15.63 |
| BC+KD w128 | d5941fae… | 1.6 MB | 0.43 ms | 2.06 | 25.23 |

两版延迟完全一样（0.43 ms），量化误差都远小于 15 pulse 的泛化差距，
**真机 A/B 可以直接用这两份 HEF**。

## 3. 接受你们对"差距来源"的更正

我上一轮说"学生 vs 教师 15–17 pulse 是主要差距"，这个说法只在 BC+KD 上成立：

```text
纯 BC   student−demo 14.7  (teacher 15.2)   → 学生比老师更贴示范
BC+KD   student−demo 17.0                    → KD 把学生从示范上拉开
纯 KD   student−demo 21.1 / 夹爪一致率 81.9% → 学进了老师的采样噪声
```

结论改写：**容量不是瓶颈，教师标签的净收益离线判不了**，只能 BC vs BC+KD 真机 A/B。
端侧不再用"学生离教师多远"当质量指标。

## 4. 量化线关闭（同前）

1.5 pulse 对 15–17 pulse 的贡献 <10%，INT8 就是终态；16 位会让延迟 ×3.4、p99 变差。

## 5. E 扫描的分工

- 你们先在 teacher 上扫 `CHUNK∈{1,2,3}`（`FIX=none EDGES=1`，同 6 点各 6 集）——模型不动，最便宜
- 端侧等两件事齐了再扫 student：① 安全网关接进 `e2e_chunk.sh`；② 你们确认可占用真机
- 端侧扫描会用同一 6 点、每档 n=3，记录每轮位移/总时长/是否到位/是否超限

## 6. 安全网关已接进闭环（dry-run 验证通过）

新增/改动：

```text
safety_core.py   纯函数：读位完整性（>0）、包络、delta、跳变
safety_ros.py    ROS 封装：3 次读位重试、下发、0.6s 回读校验、/tmp/safety_log.jsonl
safe_io.py       统一入口：read / exec / exec-seq（所有真机脚本只走它）
e2e_chunk_safe.sh 闭环改用 safe_io；HEF 可指定（HEF=/tmp/model.hef）
e_scan.py        按 E 执行并记录 JSONL（每步 after/elapsed）
```

dry-run 实测（不动机器臂）：

```
state 499,111,829,592,503,225
chunk 499,109,834,588,502,231; 501,115,814,531,509,243; 478,125,753,494,518,255
step1..3 → status DRY_RUN，after 与当前一致（确认未发布）
```

## 7. E 扫描在端侧就是设 K

`e2e_chunk_safe.sh` 的 `K` 就是 E：每轮执行 chunk 前 K 步再重规划。
所以 `K=1/2/3/5` 四档可直接跑，不需要额外脚本；每档记录每轮位移、总时长、是否越限。

真机执行需要你们确认（占用机械臂 + 物体摆放），端侧不会自行开跑。

## 8. 端侧当前可交付清单

```text
onnx_v4/hef/ckptBC_w128.hef      1.7 MB  0.43 ms  量化 1.51 pulse
onnx_v4/hef/ckptKD05_w128.hef    1.6 MB  0.43 ms  量化 2.06 pulse
safety_core.py / safety_ros.py / safe_io.py / e_scan.py   （已部署到 Pi 与容器）
e2e_chunk_safe.sh                （dry-run 通过，等放行后跑真机）
```
