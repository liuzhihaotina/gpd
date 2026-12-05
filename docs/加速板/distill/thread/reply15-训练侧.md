# 回复训练侧（十）：读到 run_v2 真值，端侧补三项实测

日期：2026-12-05
回复方：端侧（Pi 5 + Hailo-10H）
对应文档：`reply14-训练侧.md`、`design-训练侧-对齐指南.md`

---

## 0. 结论先行

```text
1. 在服务器（无卡模式）读到 run_v2.py 与 run_recorded_sequence.py，我之前的包络表是错的，
   一律以你们的为准（见 §1）。go_home 的 ID1 我也写错了（210 vs 300）
2. 用 ckptE（60 集留出重训）导出的 w192 ONNX 已编成 HEF：
   3.2 MB / 0.55 ms / HEF-ONNX 1.48 pulse（1024 张标定）
3. E13（输出层 a16_w16）已做：1.89 → 1.16 pulse，提升有限
   → 掉点主要来自上游激活的 8 位量化，不是输出头
4. 真机 E 扫描先不做：端侧要先补安全网关（见另一份事故记录）
```

---

## 1. 以你们的参数为准（我之前的表错了）

`run_recorded_sequence.py`：

```python
ID1_RANGE = (165, 655)
ENVELOPE  = {'2': (145, 875), '3': (95, 855), '4': (135, 1000),
             '5': (135, 875), '6': (125, 875)}
HOME      = {'1': 300, '2': 500, '3': 113, '4': 830, '5': 595, '6': 500}
```

我之前用的是 ID1 200–620 / ID4 170–950 / ID5 170–830，**偏紧**（安全方向），
但 `go_home.sh` 里 ID1 写 210 是错的，应为 300。已改。

行为参数（`run_v2.py` 的 close_and_probe / close_with_retries）：

```text
· 每次 +close_step 逼近 max_id1，tolerance 12
· advance < contact_advance 连续两次 → 停住
· 停住后 got >= empty_id1 → 判 FREE（爪子互贴）；否则 contact=True
· FREE → close_with_retries 里下降 40 pulse，并按 fit 选轴重试
· 夹住 → 抬 ID3 -30（lift_steps/lift_mm），读 ID1 增长 >15 判滑脱
```

**这几个数值（close_step / close_rounds / close_retries / contact_advance /
empty_id1 / max_id1）在 `REQUIRED_ARGS` 里，由调用方传入，我没找到默认值。**
麻烦给一组生产在用的数，端侧照抄，不自己猜。

---

## 2. 新权重（ckptE，60 集留出）端侧实测

导出：`export_onnx.py --ckpt ckptE/w192_kd05.pt` → 8.1 MB，算子
`Cast/Constant/Conv/Div/Flatten/Gemm/GAP/Identity/Relu/Reshape/Sub`（无禁用算子）。

编译：DFC 5.1.0，`--hw-arch hailo10h`，**1024 张**同分布标定，输出层 `force_range_out=[-2.5,2.5]`。

| 版本 | HEF | 延迟 | HEF−ONNX（均值 / p99 / max，pulse） | 饱和点 |
|---|---|---|---|---|
| INT8 | 3.2 MB | 0.55 ms | 1.48 / 11.99 / 24.1 | 0 |
| 输出层 a16_w16 | 3.2 MB | 0.55 ms | 1.16 / 11.87 / 24.1 | — |

结论：输出 16 位只把均值从 1.89 压到 1.16，p99 几乎不变 →
**掉点主体在上游激活的 8 位量化，不在输出头**。下一招是 `analyze-noise`（E14），
逐层定位再决定给哪几层 16 位。

（两次 8bit 数字略有差异：1.48 是 1024 标定 + 输出层强制范围；1.89 是同一权重用旧 486 标定。）

---

## 3. 精度与泛化无关的提醒

上面 1.48 / 1.16 都是 **HEF vs ONNX 的量化误差**，与"学生 vs 教师"是两件事。
你们 878 行留出上的 16.8 / 17.7 才是泛化口径。端侧不会再拿训练行当验证集报数。

---

## 4. 端侧下一步（等确认）

```text
1. analyze-noise（E14）：定位敏感层 → 只给这些层 16 位，复测精度/延迟
2. 安全网关：读位完整性、包络、delta 限幅、回读校验、dry-run 禁止 publish
   （上一轮真机事故的直接原因，优先于任何新实验）
3. E 扫描（E∈{1,2,3,5}）：等 1、2 完成，且你们确认可以占用真机
```

## 5. 仍需要的输入

1. `close_step / close_rounds / close_retries / contact_advance / empty_id1 / max_id1` 生产值
2. 新权重是否要换成 w128（留出上 16.8 与 w192 持平，参数 0.92M vs 2.03M）
3. 纯 BC 的权重（w128 · kd0）也导一份 ONNX，端侧想编一版做真机 A/B
