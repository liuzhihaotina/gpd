# 人工采集命令（2026-11-25 版）

纯人工采集：**每一步都是你下的指令**，脚本只把它变成训练转移（快照 → 过渡）。
不需要云端检测服务时可以完全不传 `--prompt`。

---

## 0. 开工前（30 秒）

```bash
cd /ws/tools/diffusion_grasp

# 1) 机械臂在线？（只读，不动臂）
python3 scripts/health.py

# 2) 厂家自带驱动必须关掉：它和我们的 step 通道抢串口
#    （若 health 里 arm 报 busy，先关厂家 App / 驱动）

# 3) D435i 在跑？（要存外视角 / 深度才需要）
ROS_DOMAIN_ID=100 python3 scripts/ext_cam.py --probe
# 没出图：bash /ws/docs/真机/tmp/commands/start_d435i_domain100.sh
```

---

## 1. 采集（主命令）

```bash
python3 scripts/collect_manual.py --object red_block_30mm --n 20 --save-ext
```

参数：

```text
--object      物体名（写进数据集标签，必须和 data/object_profiles.json 或历史命名一致）
--n           本批成功多少集自动停（默认 10）
--save-ext    每个快照同时存 D435i 外视角 + 对齐深度
              要 cam_high（训练用）就必须加；只采腕部视角可以不加
--prompt      英文描述，启用检测和 e 指令（不用云端服务就别传）
--detector    cloud（默认）| local
--background / --lighting   数据标签，默认 plain / normal
```

**不加 `--save-ext` 采出来的集 cam_high 是黑槽**，进训练后模型学不到第三视角；
用当前这套模型（训练时 cam_high=D435i）必须加。

---

## 2. 采集时能敲的指令

```text
3=280 4=+20     舵机目标：绝对值或相对量，轴 2..6；自动拆成 ≤60 pulse 小步
z-8 x+5 y-3     抓取点按毫米移动（腕部俯仰不变）；自动拆成 ≤10 mm 小步
p+5             腕部俯仰 ±5°（抓取点保持不动）
e               专家起始：按标定律直接到物体上方（需要 --prompt）
c               闭爪到夹住为止
c+15            再收紧 15 pulse（软/细物体）
o               张开
l / l+100       垂直抬 30 mm / 100 mm
pl=中           放到某个区域（左上/上/右上/左/中/右/左下/下/右下，或 pl=u,v）
s               打印当前位形、抓取点、检测结果
y / n           结束这一集：成功 / 失败（会自动放回→张爪→回 HOME）
q               结束且不保存（同样会收尾回 HOME）
```

一条命令里可以写多步，按顺序执行：`3=280 4=+20 z-5`。

---

## 3. 采完一集 / 一批之后

```bash
# 重建训练集（data/episodes + index.csv），训练读这里
python3 scripts/build_dataset.py

# 回填 u/v（build_dataset 会清掉这些字段，必须重跑）
python3 scripts/backfill_uv.py --apply

# 逐集体检：PASS/FAIL、覆盖网格、近似重复
python3 scripts/check_collect_spec.py --since $(date +%Y%m%d)
```

中间产物在 `data/collect/<日期>/{pending,rejected}/<时间戳>/`：

```text
pending    采完但还没 promote
rejected   判定废掉的（写 README.md 说明原因）
```

中断的集一定在目录里写 `README.md` 记原因，保留在 pending，方便以后追溯。

---

## 4. 一次典型会话（红木块 9 格补数据）

```bash
cd /ws/tools/diffusion_grasp

# 摆到 u≈186 v≈125，采 5 集
python3 scripts/collect_manual.py --object red_block_30mm --n 5 --save-ext
# 换下一个位置，重复；九个位置：
#   186/125  343/125  500/125
#   186/228  343/228  500/228
#   186/332  343/332  500/332

# 全部采完
python3 scripts/build_dataset.py
python3 scripts/backfill_uv.py --apply
python3 scripts/check_collect_spec.py --since $(date +%Y%m%d)
```

---

## 5. 数据集重建后的固定动作（容易忘）

```text
build_dataset 会重建 data/episodes：
  · 必须接着跑 backfill_uv --apply，否则 u/v 是空的
  · 之后 to_lerobot 才能生成 LeRobot 数据集
  · 训练前先停 serve（OOM）：
      pkill -f "[s]erve_policy.py"
```

训练（LoRA，从生产模型续 5k 步）：

```bash
ssh 到云机后：
cd /root/sla/SLA && cp -r /root/autodl-tmp/sla/ckpt/train_ours/ours6 /root/autodl-tmp/sla/ckpt/train_ours/ours11
PYTHONPATH=src SLA_STEPS=30000 XLA_PYTHON_CLIENT_MEM_FRACTION=0.92 \
  /root/autodl-tmp/sla/venv/bin/python scripts/train.py train_ours \
  --exp_name ours11 --resume --save-interval 2500
```

---

## 6. 深度通道（计划 B）现在的状态

```text
代码已就绪：collect_manual --save-ext 会把深度存成
  frames/NNN_depth.npz          原始 16-bit 深度 + 内参 + 桌面平面
  frames/NNN_depth_rgb.png      3 通道编码（视差 / 高于桌面 / 有效位）

实测 D435i 在 30 mm 方块上：有效率 0.80-0.93，顶面高度误差 ≤1 mm
但还没有任何一集带深度的数据 → 训练深度模型前，先用 --save-ext 采 40 集
```

验收（采完立刻可查）：

```bash
cd scripts && ROS_DOMAIN_ID=100 python3 depth_object_check.py -n 8 --color red
```
