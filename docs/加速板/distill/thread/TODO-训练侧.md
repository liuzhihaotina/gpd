# TODO：训练侧待办（2026-12-03）

现状：teacher 标签已生成（857 集 / 13,469 行，36 分钟）。
下面是挂起的事项，按优先级排。

---

## P0 真机验证（当前优先，其他都等它）

```text
目标：从 ours20a / ours22 / ours20b / ours24 里选一版做基线
方法：EDGES=1 的难点列 6 点（左右两列各 3 行），两臂对比
      中列不跑（历史 6/6，双方都过，纯浪费时间）

候选（离线 116 集 ID4 / net ID4 / 深度消融）：
  ours20a  16.6 / 54.1 / 无深度依赖     当前生产
  ours22   16.9 / 59.2 / 无深度依赖     边缘过采样版
  ours20b  19.8 / 71.8 / -30%          深度专精，新物体 ID4 最好 12.0
  ours24   19.5 / 68.3 / -25%          B 线 + 边缘过采样

建议先跑 ours22 vs ours20a（A 线内部：边缘数据有没有用），
若两臂打平，再拿赢家 vs ours20b（深度专精值不值）。
```

## P1 蒸馏交付物（2026-12-03 已完成 1-4）

```text
1. 行数口径 —— 已核对，不需要改
   labels 857 npz / 13,469 行 与 lerobot857 逐集长度【多重集完全一致】
   13,596 是 steps.jsonl 原始行数，to_lerobot 每集丢 1-2 帧（无 ext 图等），
   所以"差 127 行"是对错口径，不是缺数据

2. student 数据分片（25 分钟）
   12 通道（cam_high RGB 3 + wrist RGB 3 + state 6 平面），160×160 uint8
   每片 500 行，含图像 + state 平面 + action_gt
   存 /root/autodl-tmp/sla/distill/student_shards/

3. norm_stats.json（5 分钟）
   state 每维 q01/q99（6 维，顺序 2,3,4,5,6,1）
   action 每维 q01/q99（同序）

4. 训练脚本（20 分钟）
   Safe 结构（Conv-BN-ReLU ×7 + GAP + FC），width 64/128 可配
   损失 0.5*MSE(gt)+0.5*MSE(teacher)，夹爪权重 1.0、其余 0.7
   导出 ONNX 时自动算子审计（禁 If/Loop/Attention）
```

## P2 蒸馏训练与交付（2026-12-04 更新：teacher 已钉版本，v3 交付）

```text
teacher 定版：ours20a/29999（旧标签 meta 只写 "served"，版本不可考，已全部重跑）
新标签：labels20a（857 集 / 13,469 行，meta 写死版本）+ labels_eval116（116 集）
新三档（都在 student_shards_20a 上训）：
  w64  20ep  val 0.0226  student-demo 12.4
  w128 20ep  val 0.0210  student-demo 10.8   ← 加速备选
  w192 40ep  val 0.0188  student-demo  8.8   ← 推荐
  注意：w192 20ep 只有 0.0226（欠训），必须 40 epoch
  QDQ：w192 量化损失 0.2 pulse，掉点仍全部来自"学生≠老师"
交付目录：/ws/docs/加速板/distill/onnx_v3/
  onnx 三档 + norm_stats.json + teacher_eval116.tar.gz + val674.csv + ref_12ch.py + calib_512.npz
```

## P2 原计划（历史）

```text
5. ✅ 三档都训完（每档 4-6 分钟）：w64 0.23M / w128 0.92M / w192 2.07M
6. ✅ ONNX 三档已交 /ws/docs/加速板/distill/onnx/（含 norm_stats + calib_512）
7. ✅ 量化预演 QDQ：w128 量化损失 0.3 pulse ≈ 0，掉点全来自学生≠老师
   验证 pulse MAE：w64 12.3 / w128 10.3 / w192 9.8
   学生 vs 示范 10.7，老师 vs 示范 12.6（学生已略优于老师）
8. 待做：真机对比 student(w128) vs teacher（同 6 点难点列）
```

## P3 已确认的口径（不用再讨论）

```text
· H = 10 控制步，不插值
· 前 5 维 delta + 第 6 维绝对夹爪
· 图内归一化 (x-127.5)/127.5，输入 uint8 0-255
· state 6 层填归一化后的值，标定集里必须是真实 state
· host 端顺序：dequantize → 反归一化 → action_abs[:5] = state[:5] + delta
· teacher 暂定 ours20b（ID4 最好）；若选 ours22，重跑标签 45 分钟
```

## 已交付

```text
✅ student_onnx_v2.tar.gz（w64 2.48M / w128 9.59M / 9ch w64，含图内归一化）
✅ teacher 标签 857 npz / 13,469 行（与 lerobot857 逐集长度一致，无需重跑）
✅ student_shards（27 片 / 13,469 行 / 1.2GB）+ norm_stats.json
   x(N,6,160,160 uint8 外视+腕部) state_norm(N,6) y_gt/y_te(N,10,6)
   注：npz 的 action_gt 是占位（当前位形 repeat），真值改从 steps.axes 的 t+k 重建
✅ train_distill.py（Safe 7×conv stride2 + GAP + FC，图内归一化）
✅ eval_distill.py（pulse MAE，student-teacher / student-demo / teacher-demo）
✅ export_onnx.py（opset13 + 禁用算子审计）
✅ 第一版训练：w64 / 0.23M 参数 / 20 epoch / 4.5 分钟 / val 0.0215
   验证行 674：student-teacher 均值 12.3 pulse，student-demo 12.4，teacher-demo 12.6
   → student 已等于 teacher 上限；夹爪开合一致率 student 93.4% / teacher 90.6%
✅ student_safe_12ch_160_w64_innorm.onnx 0.93 MB
   算子 Cast/Conv/Div/Flatten/Gemm/GAP/Relu/Sub/Reshape（无禁用算子）
```
