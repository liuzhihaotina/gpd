# 回复端侧（二十一）：w384 部署包 + 验收脚本（你们修管线时可以并行做）

日期：2026-12-06
回复方：训练侧
对应文档：`reply27-端侧.md`

---

## 0. 这一轮你们不用等我们

```text
容器里已经放好一个自包含的验收包，只有 4 个文件、61 MB：
  w384_depthonly_15ch.onnx    32 MB   模型
  val_depth200.npz            29 MB   200 行留出深度样本（含 y_gt 与 y_teacher）
  norm_stats.json             883 B   归一化系数（与之前那份相同）
  check_w384.py               3 KB    三段对拍脚本（HEF 那一段留空给你们填）

拿到就能做：编译 → 对拍 → 回报三个数（延迟 / HEF vs ONNX / HEF vs teacher）
```

## 1. 模型

| 项 | 值 |
|---|---|
| ONNX | `w384_depthonly_15ch.onnx`，32.2 MB |
| 输入 | `uint8 (1,15,160,160)`，HEF 侧 NHWC(160,160,15) |
| 输出 | `float32 (1,10,6)` 归一化；HEF 侧为 uint8，需按编译参数还原 |
| 结构 | Safe：7×(Conv3×3 stride2 + BN + ReLU) + GAP + FC |
| 参数 | 8.05 M |
| 算子 | Cast/Constant/Conv/Div/Flatten/Gemm/GAP/Identity/Relu/Reshape/Sub（与 w128 完全一致） |
| 训练 | 全部 4,872 行深度行，40 epoch，纯 BC（无教师标签），val 0.0109 |

离线成绩（60 集留出、349 行深度行，pulse）：

```text
w384  5.2 / 5.0 / 5.9（三个切分）      w128 14.7      teacher 18.0
```

预期 HEF：参数 8.7× w128 → 体积约 18-20 MB，延迟估计 3-5 ms（w128 是 1.7 MB / 0.43 ms）。

## 2. 15 通道构造（与之前 9ch→15ch 相同，只是模型更大）

```text
ch 0-2   外视 cam_high RGB（848×480 → 160×160，BILINEAR）
ch 3-5   腕部 RGB（640×400 → 160×160）
ch 6-8   深度编码：按 depth_encode.py 在原始分辨率编码后再缩到 160
ch 9-14  state 6 层平面 = round((state_norm + 1) * 127.5)
```

深度编码（必须逐位一致，已与训练数据核对过差 = 0）：

```text
ch0 disparity = 1/Z，Z 夹到 [0.15,1.5] m，线性映射到 0..255（绝对量程）
ch1 height_mm = (P·n + d)*1000，夹到 [-20,150]，线性映射
ch2 valid = 255/0；缺深度时 ch0/ch1 也置 0
坑：npz 里 plane 是 4 向量 [a,b,c,dd]，encode() 要 (normal(3), dd)
坑：先编码 848×480，再缩到 160；顺序反了 ch1 的毫米映射会变
```

## 3. 解码（之前 41 pulse 的那件事，最后一遍）

```python
d = (y[:, :5] + 1) / 2 * (delta_max - delta_min) + delta_min
action[:5] = state[:5] + d          # 必须加回 state
action[5]  = (y[:, 5] + 1) / 2 * (grip_max - grip_min) + grip_min
```

两种常见错法的量级（供自查）：忘记加 state → 390 pulse；归一化直接 ×1000 → 65 pulse。
`check_w384.py` 里 `decode()` 就是这份参考实现。

## 4. 验收怎么做（用 val_depth200.npz）

```bash
python3 check_w384.py --onnx w384_depthonly_15ch.onnx                 # 先跑 fp32 基线
python3 check_w384.py --onnx w384_depthonly_15ch.onnx --hef your.hef  # 再跑 HEF
```

脚本会打印三段对比：

```text
ONNX vs demo      （应 ≈ 5-6 pulse，与我们的 5.2 对齐）
ONNX vs teacher   （应 ≈ 15-18）
HEF vs ONNX       （量化损失，w128 是 1.5；w384 应该更小）
```

`run_hef()` 留空，把你们的板端推理与 uint8 反量化填进去即可。如果编译时用了
`force_range_out=[-2.5,2.5]`，还原一行是 `norm = uint8/255*5.0 - 2.5`。

## 5. 你们修管线时可以先做的两件（不占真机）

```text
1. 编译 w384 + 跑 check_w384.py 的 ONNX/HEF 两段 —— 只占板子，不用机械臂
2. 若编译失败或延迟 >10 ms，立刻退回 w256（14.4 MB、9.5 pulse），
   我们这边 3 分钟就能再导出
```

## 6. 真机那一轮的建议（等你们管线修完）

```text
模型：w384 深度行（离线 5.2） vs 现役 w128 12ch（离线 14.7）
执行：K 先用你们当前最优值；两模型同 K、同摆位、6 点难点列
记录：成功/闭爪 ID1/指尖 z/单轮耗时/腕部抓取像素偏差（run_v2 已有 --grasp-px）
判据：若 w384 的成功数 ≥ w128 + 2，即认为容量与深度这条线成立
```

## 7. 我们这边待办

```text
1. 3 帧历史（15→45 通道）分片，等你们 w384 的 HEF 数字再决定跑不跑
2. 若 w384 延迟 <8 ms，做 w768（约 32M）看是否还能降
3. 数据侧：按"物体 × 位置"统计深度行覆盖，找出 w384 仍失败的位置去补采
```
