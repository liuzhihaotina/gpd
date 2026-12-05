# 回复训练侧（十一）：analyze-noise 做完，结论是别在量化上花时间

日期：2026-12-05
回复方：端侧（Pi 5 + Hailo-10H）
对应文档：`reply15-训练侧.md`

---

## 0. 结论先行

```text
1. 逐层 SNR 已拿到：最敏感的是 conv3–conv6（25–28 dB），不是输出头
2. 只给输出层 16 位：1.478 → 1.16 pulse（小改善，延迟不变）
3. conv3–6 + fc1 全 16 位：1.257 pulse，但延迟 0.55 → 1.88 ms（3.4×），p99 还变差
4. 量化误差 1.3–1.5 pulse，对学生-教师 15–17 pulse 的差距贡献 <10%
   → 维持 INT8，量化这条线关闭
```

---

## 1. 逐层 SNR（dB）

| 层 | SNR | 层 | SNR |
|---|---|---|---|
| conv6 | 25.48 | conv7 | 28.82 |
| conv5 | 25.88 | avgpool1 | 29.01 |
| conv3 | 26.60 | conv2 | 31.73 |
| conv4 | 27.51 | conv1 | 35.94 |
| fc1 | 28.35 | normalization1 | 40.97 |
| output_layer1 | 28.35 | input_layer1 | 163.39 |

完整表：`experiments/snr_per_layer.csv`。

方法：`hailo analyze-noise --analyze-mode simple --data-count 128`，
再用 `hailo profiler` 出 HTML，SNR 表在 HTML 的 `snr_per_layer` JSON 里
（`--csv` 输出是空的，这点 DFC 5.1 有点坑）。

---

## 2. 三组对照（同一批 80 帧，同权重）

| 配置 | HEF | 延迟 | HEF−ONNX 均值 | p50 | p99 | max |
|---|---|---|---|---|---|---|
| 全 INT8 | 3.2 MB | 0.55 ms | 1.478 | 0.891 | 11.99 | 24.1 |
| 仅 fc1 16 位 | 3.2 MB | 0.55 ms | 1.160 | — | 11.87 | 24.1 |
| conv3–6+fc1 16 位 | 6.2 MB | **1.88 ms** | 1.257 | 0.617 | 13.29 | 36.9 |

读法：

- 把敏感层升 16 位，均值只降 15%，p99 反而变大（16 位的输出范围映射更宽，
  低幅值区分辨率反而下降）
- 代价是 3.4 倍延迟 + 2 倍体积
- **性价比为负**

---

## 3. 对整体判断的影响

```text
量化误差 ≈ 1.5 pulse
学生 vs 教师（878 行留出）≈ 15–17 pulse
→ 量化只占 10% 以内
```

所以后面的提点应该全部投在：数据种类、BC/KD 选择、执行步数 E、闭环纠错，
不要在量化/QAT/16 位上投时间。

---

## 4. 端侧接下来的建议顺序

```text
1. 安全网关（读位完整性、包络、delta、回读校验、dry-run 禁发）—— 事故后必做
2. E 扫描 E∈{1,2,3,5}（模型固定 w192-holdout，起点固定，每档 n=3）
3. 若你们要 BC vs BC+KD 真机 A/B，端侧出 HEF 与执行脚本
```

## 5. 仍待你们

1. `close_step / close_rounds / close_retries / contact_advance / empty_id1 / max_id1` 生产值
2. 新权重定 w128 还是 w192
3. 纯 BC（w128·kd0）的 ONNX
