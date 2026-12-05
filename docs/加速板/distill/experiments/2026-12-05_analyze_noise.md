# 2026-12-05 analyze-noise（E14）：逐层 SNR 与混合 16 位

对象：ckptE 留出重训的 w192（`student_w192_holdout_w192.onnx`）
流程：DFC 5.1.0，`--hw-arch hailo10h`，1024 张标定，输出层 `force_range_out=[-2.5,2.5]`

## 方法

```bash
hailo analyze-noise student_safe_12ch_160_w192_innorm_optimized.har \
    --data-path /tmp/cal1024 --data-count 128 --analyze-mode simple
hailo profiler student_safe_12ch_160_w192_innorm_optimized.har --out-path prof.html
# SNR 表嵌在 prof.html 的 JSON 里（键名 "snr_per_layer"），抽出成 snr_per_layer.csv
```

## 逐层 SNR（dB，越低越敏感）

| 层 | SNR |
|---|---|
| conv6 | 25.48 |
| conv5 | 25.88 |
| conv3 | 26.60 |
| conv4 | 27.51 |
| fc1 | 28.35 |
| output_layer1 | 28.35 |
| conv7 | 28.82 |
| avgpool1 | 29.01 |
| conv2 | 31.73 |
| conv1 | 35.94 |
| normalization1 | 40.97 |
| input_layer1 | 163.39 |

完整表：`snr_per_layer.csv`。

## 三组对照

| 配置 | HEF | 延迟 | HEF−ONNX 均值 | p99 | 说明 |
|---|---|---|---|---|---|
| 全 INT8 | 3.2 MB | 0.55 ms | 1.48 pulse | 11.99 | 1024 标定 |
| 仅输出层 a16_w16 | 3.2 MB | 0.55 ms | 1.16 | 11.87 | 提升有限 |
| conv3–6 + fc1 都 16 位 | 6.2 MB | **1.88 ms** | **1.257** | 13.29 | 实测 |

结论（暂时）：

- SNR 最低的是 conv3–conv6（25–28 dB），与"掉点来自上游激活"的判断一致
- 只把输出层升到 16 位收益很小（1.48 → 1.16），说明误差主要在前面
- conv3–6 混合 16 位已编好，HEF 从 3.2 MB 涨到 6.2 MB，延迟待上板测

## 结论（实测后）

```
INT8          0.55 ms   HEF-ONNX 1.478 pulse  p99 11.99
mix16         1.88 ms   HEF-ONNX 1.257 pulse  p99 13.29
```

- 延迟涨 3.4 倍，误差只降 15%，p99 反而变差
- 量化误差（1.3–1.5 pulse）相对"学生 vs 教师 15–17 pulse"的差距不到 10%
- **量化不是瓶颈，维持 INT8**，精度这条线到此为止
