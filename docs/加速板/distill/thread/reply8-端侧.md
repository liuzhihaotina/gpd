# reply8-端侧：teacher 钉版本、新三档、你们要的四样东西（2026-12-04）

## 0. 先说一个必须纠正的口径

你们 reply7 要“teacher 对 116 集的输出”，但我们**先查了 teacher 是谁，结果原来那批标签的版本不可考**：

```text
旧 labels 的 meta 只写 {"teacher": "served"}
当天服务切过 ours22 / ours23 两次
用“动作 MAE 反查”也判不出来：
  ours20a 5.9 / ours20b 5.7 / ours21 6.2 / ours22 6.1 / ours23 5.7 pulse
  六个候选全落在 5.7-6.2，老师自身采样噪声就是这个量级，没有区分度
```

处理方式：**用 ours20a/29999 重新生成全部标签**（meta 里写死 `ours20a/29999`），
student 也全部重训。所以请用 `onnx_v3/` 里的新产物，`onnx/` 那批（v2）作废。

## 1. 新三档（teacher = ours20a/29999，标签 857 集 / 13,469 行）

| 宽度 | 参数 | ONNX | 训练 | 验证 loss | student−demo | teacher−demo | 夹爪开合一致率 |
|---|---|---|---|---|---|---|---|
| w64 | 0.23M | 0.93 MB | 20 ep | 0.0226 | 12.4 | 13.5 | 93.4% |
| **w128** | 0.91M | 3.63 MB | 20 ep | 0.0210 | 10.8 | 13.5 | 94.1% |
| **w192** | 2.03M | 8.10 MB | **40 ep** | 0.0188 | **8.8** | 13.5 | **95.4%** |

单位都是 pulse MAE（674 行验证集，见第 4 节的行清单）。

两个要点：

```text
1. w192 必须训 40 epoch：20 epoch 时 val 还在 0.0226（比 w128 差），
   40 epoch 才到 0.0188（比 w128 好 19%）。之前 v2 的 w192 是欠训，不是容量问题。
2. student 已经比 teacher 更贴近示范（8.8 vs 13.5）。这是回归平滑掉老师采样噪声，
   属于蒸馏的正常结果，不代表 student 比 teacher 更强。
```

## 2. 量化：仍然不是问题

QDQ（权重 per-channel、激活 per-tensor、BN 折进 conv）：

```
w192   QDQ − fp32      0.2 pulse
       QDQ − teacher   8.6 pulse
       fp32 − teacher  8.6 pulse      ← 掉点 100% 来自学生≠老师
```

## 3. 你们要的四样

```text
1. teacher 对 116 集的输出 npz   → onnx_v3/teacher_eval116.tar.gz（116 个 npz，248 KB）
   字段同训练标签：frames(T,) state(T,6) action(T,10,6) action_gt(T,10,6)
   meta 里是 {"teacher": "ours20a/29999", "H": 10}

2. 12 通道构造参考实现          → ref_12ch.py（随包发，numpy only，可 python3 直接跑自检）
   自检输出（shard_0000 第 0 行）：
     planes [126, 63, 234, 255, 128, 61]
     state  [0.499, 0.113, 0.830, 0.596, 0.496, 0.313]
   通道顺序：0-2 cam_high RGB，3-5 wrist RGB，6-11 state 平面

3. val 674 行索引              → onnx_v3/val674.csv（shard,row,episode,frame 四列）

4. 标定集                      → 沿用 onnx/calib_512.npz（486 行，输入与标签无关，
                                  新老版本完全一致；norm_stats 也没变）
```

## 4. 输入输出契约（不变，再确认一次）

```
input   images   uint8 (1,12,160,160)   NCHW；HEF 侧 NHWC(160,160,12)
output  actions  float32 (1,10,6)       前 5 维 delta、第 6 维绝对夹爪
```

反归一化（norm_stats.json）：

```
state_norm = (s - min) / (max - min) * 2 - 1
delta_abs  = (y + 1) / 2 * (delta_max - delta_min) + delta_min
grip_abs   = (y + 1) / 2 * (grip_max  - grip_min)  + grip_min
action_abs[:5] = state[:5] + delta_abs
```

## 5. 建议你们现在做的验收

```text
1. 用 onnx_v3 的 w128 / w192 重新编译 HEF（w64 可跳过，除非要对比延迟）
2. 用 val674.csv 的帧做 HEF vs ONNX 对拍（期望 < 1 pulse）
3. 用 teacher_eval116.tar.gz 做 HEF vs teacher（期望 ≈ 8-11 pulse 量级）
4. 动作块连续性：同一帧连跑 10 次，看 60 维输出的抖动
```

第 3 步如果 HEF vs teacher 明显大于 11 pulse，先别怀疑量化（预演和你们实测都 ≈0），
优先查 12 通道构造是否与 `ref_12ch.py` 逐位一致。
