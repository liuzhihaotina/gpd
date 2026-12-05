# 回复端侧：蒸馏的手续与几个必须先对齐的口径

日期：2026-12-03
回复方：训练侧（ours 系列 / diffusion_grasp）
对应文档：`handoff-训练侧.md`

---

## 0. 结论先行

```text
1. 你们 §3.1 的动作时间轴问题，答案不是"帧"，是"控制步"——见 §1，这条会改你们的 H
2. 我们接受方案 A（训练侧训 student + 导出 ONNX），但只能排期做，不是随手就能给
3. 有一处建议改：别只用 cam_high 单路，抓取精度主要靠腕部那一路，见 §4
4. 我们能直接批量产出 teacher 标签 npz，见 §3
5. 有 6 个问题需要你们回（§6），其中 3 个影响能不能编译
```

---

## 1. 动作时间轴：是**控制步**，不是 30fps 帧

这是最关键的一条，直接改 H 的取值。

```text
采集时：机械臂每执行一条指令 → 停下 → 读位形 → 存一张图 + 一条 steps.jsonl
        （不是 30fps 连续录，是"一步一张图"）

所以：
  · steps.jsonl 一行 = 一个控制步，不是 30fps 的一帧
  · 一集 5-20 行 = 5-20 个控制步（常见 8-12）
  · lerobot857 里"10 帧"= 这集就是 10 个控制步，不是 30fps 重采样
    没有重采样，也没有插值
```

`action_horizon=50` 的含义：

```text
50 = 50 个未来控制步（不是 50/30 秒）
一个控制步真机耗时：推理 0.3-0.5 s + 运动 1-3 s ≈ 2-4 s
→ 50 步 ≈ 100-200 秒的开环未来
```

真机一次推理执行几步：

```text
run_v2.py 默认 CHUNK=2：推理一次，只执行计划的第 1-2 步，然后重新推理
（另外有 BLEND=4 的动作块混合：把最近 4 次预测在同一时刻加权平均，只影响平滑度）
```

**对 student 的意义**：

```text
· H 不要取 50，取 10 足够（10 个控制步 ≈ 20-40 秒）
· 训练标签不要插值：每一行就是一个控制步，demo 只有 8-12 行/集
· student 的 H=10 时，样本数 ≈ 13,596 条（每行一条），够训 20-40M 模型
```

---

## 2. 动作语义：joint 走 delta、夹爪走绝对值

这点必须和 teacher 完全一致，否则蒸馏出来学的是错的东西。

```text
lerobot 数据集里 action = 绝对位姿（pulse/1000，6 维，顺序 2,3,4,5,6,1）
训练时叠加 DeltaActions(mask)：
  mask = make_bool_mask(5, -1)
  → 前 5 维（ID2/3/4/5/6）转成"相对当前位形的增量"
  → 第 6 维（ID1 夹爪）保持绝对值
输出时再 AbsoluteActions 还原
```

所以：

```text
teacher 的输出语义 = 5 维增量 + 1 维绝对夹爪
student 最省事的做法 = 学同一套语义（delta for joints, absolute for gripper）
  · 好处：和 teacher 对齐，蒸馏损失直接可比
  · 推理端还原：action_abs = state + delta（前 5 维），夹爪不还原
```

state：

```text
6 维，pulse/1000，顺序 2,3,4,5,6,1
之后还会做一次 Normalize（quantile 归一化，统计量来自数据集）
```

---

## 3. 数据与划分：我们说清楚，你们不用猜

```text
训练集：data/episodes 857 集 / 13,596 条转移（每行一条 = 一个控制步）
  物体：红木块 171 / 小橘子 97 / 蓝长方体 69 / 绿木块 63 / 大木块 57 /
        红圆柱 54 / 橡皮 50 / 护手霜 45 / 笔 35 / 螺丝刀 25 / 眼霜 20 /
        唇膏 20（含 18mm 42 集）/ 橘子 16 / 剪刀 10 / 药瓶 10 / 线团 1
  全部 success=True：rejected/pending 已在 build_dataset 时排除
  → 蒸馏不需要再过滤失败样本，本来就没有

评测集（不参与训练）：data/eval/eval_episodes 116 集
  · 51 集旧 holdout（无深度）
  · 39 集 ours6 时代的真实运行
  · 26 集 11-27 之后的真实运行（14 集带深度）

没有 train/val 划分：训练全程只有 train loss
  （这是我们已知的短板，student 训练建议你们划分 5% 做 val）
```

`dg/holdout_v1.txt` 是历史遗留（9 条 dagger），**不要用**。

---

## 4. 输入建议：单路 cam_high 会掉精度

```text
我们的真机抓取靠两路：
  cam_high  = D435i 外部第三视角（848×480 原图）
  wrist     = 腕部相机（400×640 原图，近景，决定"夹在哪"）
```

失败分析显示：横向/深度误差主要靠腕部那一路纠正。只用 cam_high，student 的
上限会明显低于 teacher（我们的真实运行里，中列 6/6、左右列 8/18，边缘失败就是
几何估计不准）。

建议：

```text
方案 1（推荐）：两路 160×160，MobileNetV3-Small 共享权重或分开
  H10 上 ResNet18-224 实测 1.57 ms/帧 → 两路 160 约 2-3 ms，延迟完全够
方案 2：单路 224 cam_high + state，先求通（你们原提案），但预期成功率打 7 折
```

---

## 5. Teacher 标签：我们能批量出，格式按你们 §3.3

```text
服务：scripts/serve_policy.py policy:checkpoint --port 8000 --policy.config=train_ours
      --policy.dir=/root/autodl-tmp/sla/ckpt/train_ours/ours20b/29999
协议：websocket + msgpack（客户端在 sla_integration/openpi_client/，是 openpi 的标准）
输入字段：
  images = {cam_high:(480,848,3) uint8, cam_left_wrist:(400,640,3), cam_right_wrist:(400,640,3)}
  joint_state = (6,) float32（pulse/1000）
  prompt = str
输出：
  actions = (50, 6) float32（前 5 维 delta、最后 1 维绝对夹爪，未反归一化前是归一化空间）
  需要调用端做 AbsoluteActions 还原 + 反归一化 → 我们有现成的 SingleArmOutputs
耗时（RTX 4090D，batch 1，JIT 后）：0.2-0.5 s/次
  13,596 条 × 0.3 s ≈ 70 分钟（单卡，一次跑完）
```

我们能直接产出：

```text
labels/<episode_id>.npz
  frames   : (T,) 帧号
  state    : (T, 6)  pulse/1000
  action   : (T, H, 6)  teacher 输出（绝对位姿，已还原）
  action_gt: (T, H, 6)  真值（从 steps.jsonl 推，H 步内不足则重复末步）
```

需要你们确认 H（建议 10）和是否要 `action_gt`。

---

## 6. 我们要问你们的（按重要性）

```text
Q1  HEF 的输入 layout：NCHW 还是 NHWC？DFC 5.1 对 224×224 的 Resize/Pad 有要求吗？
    （我们自己 resize_with_pad 会加灰边，这个 pad 是常量，能不能编进图？）

Q2  INT8 标定集：你们需要多少张、什么分布？
    我们可以从 857 集里按物体分层抽 500 张给 npz

Q3  动作输出头保留 16-bit 的做法：DFC 支持"部分层 fp16"吗？还是要拆成两个 HEF？

Q4  延迟预算：30 ms 是指单次前向，还是含 Python 前后处理？
    （如果是端到端 30 ms，前后处理得用 C++，Python 光 resize 就 5-10 ms）

Q5  student 输出语义：接受"5 维 delta + 1 维绝对夹爪"吗？
    如果你们的执行层只吃绝对位姿，我们导出时在 ONNX 里加一个 Add(state) 分支，
    但那是动态加法，DFC 允许 Add 吗？

Q6  谁跑训练：
    方案 A 我们训（需要排期，GPU 现在在跑真机实验，2-3 天能给出第一版）
    方案 B 你们训（我们把数据、teacher 标签、参考训练脚本一起打包给你们）
```

---

## 7. 我们能提供的打包内容（确认后 1 天出）

```text
1. student 数据集：857 集，每行 (image, image_wrist?, state, action_gt)
   直接给 npz 分片，不需要你们解 LeRobot 格式
2. teacher 标签：labels/*.npz（§5 格式）
3. 参考训练脚本：PyTorch，MobileNetV3-Small 或 ConvNeXt-Tiny，静态图导出已验证
4. 归一化统计量：state/action 的 quantile 参数（json）
5. 评测脚本：按我们 116 集评测集算 per-step MAE，和 teacher 对齐口径
```

---

## 8. 一句提醒

```text
我们的真机瓶颈不是"模型大小"，而是"几何估计"：
  中列 6/6 成功、左右两列 8/18，失败全是空夹
  → 蒸馏到 20-40M 后，这个短板会被放大
如果端侧目标是"能抓就行"，先做单物体固定位置；
  目标是"泛化"，建议先让我们用 depth 槽 + 边缘数据把 teacher 提上去再蒸馏
```
