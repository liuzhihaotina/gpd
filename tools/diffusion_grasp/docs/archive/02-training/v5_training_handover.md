# v5 训练交接文档（2026-11-08）

## 当前状态

### 数据准备完成 ✅

**本地**（`/ws/tools/diffusion_grasp`）：
- 339 集，5311 条转移
- `data/episodes/index.csv`：340 行（含表头）
- `data/excluded.csv`：22 行
- 已打包：`/tmp/episodes_full_v5.tar.gz`（403 MB）

**服务器**（`connect.bjb2.seetacloud.com:14354`）：
- episodes 目录有 340 个子目录
- **问题**：index.csv 未正确更新，训练时只读到 284 行（v4 旧数据）
- 需要重新上传完整数据包

### 训练状态 ⚠️

**已完成但无效**：
- `v5_eval`（第一次）：用了 v4 数据（243 训练 / 284 总）
  - ID1 MAE: 131.6（vs v4 的 130.2，无改善）
  - ID6 MAE: 57.1（vs v4 的 55.2，持平）
  - 训练时间：552s
  - 日志：`~/dg/v5_eval.log`

**需要重做**：用正确的 339 集数据训练 v5_eval 和 v5_all

---

## v5 数据质量分析

### 对比 v4

| 指标 | v4 (284集) | v5 (339集) | 提升 |
|---|---|---|---|
| 总集数 | 284 | **339** | +55 (+19%) |
| 转移数 | 4158 | **5311** | +1153 (+28%) |
| ID1 手调集 | 102 (36%) | **157 (46%)** | +55 (+54%) |
| 手调转移占比 | 10.2% | **14.3%** | +40% |
| 新集平均转移数 | 14.6 | **21.0** | **+44%** ✅ |

### 物体分布（前 12）

```
red_block_30mm          87 集 / ID1手调   0 集
pen_10mm                35 集 / ID1手调  31 集  ← 新增 15 集
yellow_eraser_20mm      30 集 / ID1手调  29 集
yellow_screwdriver_13mm 25 集 / ID1手调   9 集
hand_cream_30mm         25 集 / ID1手调  24 集
blue_cuboid_30mm        24 集 / ID1手调   0 集
red_cylinder_30mm       20 集 / ID1手调   0 集
eye_cream_15mm          20 集 / ID1手调  20 集  ← 新物体
lip_balm_20mm           20 集 / ID1手调  20 集  ← 新物体
wooden_block_40mm       16 集 / ID1手调   2 集
orange_55mm             16 集 / ID1手调   3 集
scissors_18mm           10 集 / ID1手调  10 集
```

### ID1 delta 分布（5311 条转移）

```
非零 (|Δ|>5):      1108 (20.9%)
大闭合 (>100):       302 ( 5.7%)
手调 (5<Δ≤100):     758 (14.3%)  ← 比 v4 的 10.2% 提升 40%
分位数 [1%, 50%, 99%]: [-2, 0, 239]
```

### 关键改善

✅ **多步接近轨迹生效**：新增 55 集，平均每集 21 转移，比全集平均（14.6）长 **44%**  
✅ **细物体覆盖充分**：笔 35 集（最细 10mm）、眼霜 20 集（15mm）、唇膏 20 集（20mm）  
✅ **手调转移比例提升**：从 10.2% → 14.3%，训练信号更强

---

## 操作步骤（按顺序执行）

### 第 1 步：清除代理（重要）

网络慢是因为 scp 走了代理。先清除：

```bash
unset http_proxy https_proxy HTTP_PROXY HTTPS_PROXY
env | grep -i proxy  # 检查是否清空
```

### 第 2 步：上传完整数据到服务器

```bash
# 本地已打包好，直接上传（403 MB，预计 2–3 分钟）
scp -P 14354 /tmp/episodes_full_v5.tar.gz root@connect.bjb2.seetacloud.com:/tmp/

# 上传进度监控（可选）
watch -n 5 'ssh -p 14354 root@connect.bjb2.seetacloud.com "ls -lh /tmp/episodes_full_v5.tar.gz 2>&1"'
```

### 第 3 步：解压并替换服务器数据

```bash
ssh -p 14354 root@connect.bjb2.seetacloud.com << 'EOF'
cd ~/dg/data
rm -rf episodes
tar -xzf /tmp/episodes_full_v5.tar.gz
ls episodes | wc -l               # 应输出 340
wc -l episodes/index.csv          # 应输出 340
find episodes -name "*.jpg" | wc -l  # 应输出 4750 左右
rm /tmp/episodes_full_v5.tar.gz   # 清理临时文件
EOF
```

**预期输出**：
```
340
340 episodes/index.csv
4750
```

### 第 4 步：启动 v5_eval 训练

```bash
ssh -p 14354 root@connect.bjb2.seetacloud.com << 'EOF'
cd ~/dg
rm -rf models/v5_eval  # 清除旧的无效模型
nohup ~/miniconda3/envs/diffusion/bin/python -u scripts/train_v2.py \
    --data data/episodes \
    --out models/v5_eval \
    --device cuda \
    > v5_eval.log 2>&1 &
echo "v5_eval 训练已启动，PID $!"
EOF
```

**监控训练进度**（预计 700–800 秒，约 12 分钟）：

```bash
# 实时查看日志
ssh -p 14354 root@connect.bjb2.seetacloud.com 'tail -f ~/dg/v5_eval.log'

# 或定期检查进度
watch -n 20 'ssh -p 14354 root@connect.bjb2.seetacloud.com "tail -2 ~/dg/v5_eval.log"'
```

**第一行应显示**：
```
episodes train 289 val 8 holdout 42  transitions 4663  load 22s  device cuda
```
（注意：训练 289 vs v4 的 243，说明新数据生效了）

### 第 5 步：检查 v5_eval 结果

训练完成后（看到 `saved ... total XXXs`）：

```bash
ssh -p 14354 root@connect.bjb2.seetacloud.com << 'EOF'
grep -E "episodes train|chosen_epoch|gate|holdout net" ~/dg/v5_eval.log | head -6
EOF
```

**关键指标**：
- `chosen_epoch`：最佳轮数（预计 120–150）
- `holdout net ID1 MAE: model XXX  mean YYY`：
  - 目标：model < 100（比 v4 的 130 改善 >20%）
- `holdout net ID6 MAE: model XXX  mean YYY  law ZZZ  -> gate PASS/FAIL`：
  - 应该 PASS

### 第 6 步：训练 v5_all（部署版）

```bash
# 读取最佳轮数
BEST_EPOCH=$(ssh -p 14354 root@connect.bjb2.seetacloud.com \
    '~/miniconda3/envs/diffusion/bin/python -c "import json; print(json.load(open(\"/root/dg/models/v5_eval/report.json\"))[\"chosen_epoch\"])"')

echo "v5_eval 最佳轮数: $BEST_EPOCH"

# 启动 v5_all 训练
ssh -p 14354 root@connect.bjb2.seetacloud.com << EOF
cd ~/dg
nohup ~/miniconda3/envs/diffusion/bin/python -u scripts/train_v2.py \
    --data data/episodes \
    --out models/v5_all \
    --device cuda \
    --all \
    --epochs $BEST_EPOCH \
    > v5_all.log 2>&1 &
echo "v5_all 训练已启动，PID \$!"
EOF
```

**监控**（预计 700–800 秒）：
```bash
watch -n 20 'ssh -p 14354 root@connect.bjb2.seetacloud.com "tail -2 ~/dg/v5_all.log"'
```

### 第 7 步：下载模型到本地

```bash
cd /ws/tools/diffusion_grasp
DATE=$(date +%Y%m%d)

# 下载 v5_eval
mkdir -p models/v5_eval_$DATE
scp -P 14354 root@connect.bjb2.seetacloud.com:~/dg/models/v5_eval/{model.pth,report.json} \
    models/v5_eval_$DATE/

# 下载 v5_all
mkdir -p models/v5_all_$DATE
scp -P 14354 root@connect.bjb2.seetacloud.com:~/dg/models/v5_all/{model.pth,report.json} \
    models/v5_all_$DATE/

ls -lh models/v5_*_$DATE/
```

### 第 8 步：真机测试 v5_all

```bash
cd /ws/tools/diffusion_grasp
python3 scripts/run_v2.py --model models/v5_all_$DATE/model.pth --steps 30
```

**重点观察**：
1. **ID5 下降深度**：能否到 350–380（vs v4 的 416）
2. **ID1 闭合时机**：是否在合适位置触发（不要在 HOME 就闭）
3. **ID1 闭合量**：能否闭到 500+（vs v4 的 384）
4. **成功率**：能否抓起物体

---

## 预期效果

### v5_eval holdout 指标（预期）

```
ID1 MAE: model 80–100  mean 60–70
  → 比 v4 的 130 改善 25–40%
  → 但仍可能比均值基线差（因为"何时闭"是硬问题）

ID6 MAE: model 50–60  mean 75  law 8.7
  → 持平或略好于 v4 的 55
  → gate PASS

训练集规模: 289 训练 / 8 验证 / 42 holdout（vs v4 的 243/8/33）
```

### 真机表现（预期）

| 指标 | v4 | v5（预期） |
|---|---|---|
| ID5 最低到达 | 416 | **350–380** |
| ID1 闭合值 | 384 | **480–510** |
| 触发闭爪时机 | step 3 | step 5–8（更深入） |
| 成功率 | 0% | **30–50%** |

### 如果 v5 仍不够好

**场景 A：ID5 下降不够（仍 > 400）**
→ 数据问题，需要再补 30–50 集"深度接近"轨迹（ID5 下降 4–5 步到 320–350）

**场景 B：ID1 闭合量不足（< 480）**
→ 模型保守，考虑：
  1. ID1 损失加权 2–3 倍
  2. 或分离 ID1 输出头

**场景 C：两者都好但仍失败**
→ ID2/ID6 横向对齐问题，需要标定数据或更精细的视觉特征

---

## 文件清单

### 本地（`/ws/tools/diffusion_grasp`）

```
data/episodes/              339 集完整数据
data/episodes/index.csv     340 行（含表头）
data/excluded.csv           21 条排除记录
/tmp/episodes_full_v5.tar.gz  403 MB 完整数据包
models/v4_{eval,all}_20261107/  v4 模型（旧）
```

### 服务器（`~/dg`）

```
data/episodes/          需要更新到 339 集
models/v5_eval/         待训练（用 339 集）
models/v5_all/          待训练
v5_eval.log            训练日志
v5_all.log             训练日志
scripts/train_v2.py    训练脚本
scripts/run_v2.py      推理脚本（本地有，服务器无）
```

### 文档

```
docs/v5_training_handover.md        本文档
docs/v4_training_summary.md         v4 总结
docs/RTX5090_training_issue.md      环境配置记录
docs/data_collection_guide.md       采集指南
```

---

## 问题排查

### 问题 1：训练时 transitions 数量不对

**症状**：日志显示 `transitions 3808`（v4），不是 5311（v5）

**原因**：
1. index.csv 未正确更新
2. 或 episodes 子目录未完整解压

**排查**：
```bash
ssh -p 14354 root@connect.bjb2.seetacloud.com << 'EOF'
wc -l ~/dg/data/episodes/index.csv          # 应该 340
ls ~/dg/data/episodes | wc -l                # 应该 340
head -2 ~/dg/data/episodes/index.csv         # 检查格式
tail -5 ~/dg/data/episodes/index.csv | cut -d, -f1  # 检查最新集 ID
EOF
```

**解决**：重新执行第 2、3 步（上传并解压）

### 问题 2：GPU 内存不足

**症状**：训练报 `CUDA out of memory`

**原因**：339 集比 284 集数据多 19%，batch size 可能太大

**解决**：
```bash
# 减小 batch size（默认 64）
python3 scripts/train_v2.py ... --batch 48
```

### 问题 3：网络上传/下载很慢

**原因**：走了代理（7890 端口）

**解决**：
```bash
unset http_proxy https_proxy HTTP_PROXY HTTPS_PROXY
# scp 不受这些变量影响，但可能有全局代理配置
```

### 问题 4：SSH 频繁断开

**症状**：命令执行一半 `Connection closed` 或 timeout

**临时方案**：
1. 拆分长命令，每步单独执行
2. 用 `nohup ... &` 放后台，避免 SSH 断开影响训练
3. 用 `screen` 或 `tmux`（服务器需安装）

---

## 性能基准

### v4 性能（作为对比基线）

| 指标 | 值 |
|---|---|
| 数据 | 284 集 / 4158 转移 |
| 训练时间（RTX 5090） | eval 556s / all 567s |
| ID1 MAE（holdout） | 130.2（比均值基线差 68） |
| ID6 MAE（holdout） | 55.2（gate PASS） |
| 真机 ID5 最低 | 416 |
| 真机 ID1 闭合 | 384（vs 目标 500+） |
| 真机成功率 | 0% |

### v5 预期性能

| 指标 | 预期 | 依据 |
|---|---|---|
| 数据 | 339 集 / 5311 转移 | +19% / +28% |
| 训练时间 | eval 700s / all 700s | 按比例估算 |
| ID1 MAE | 80–100 | 手调转移 +40%，轨迹更长 |
| ID6 MAE | 50–60 | 持平或略好 |
| 真机 ID5 | 350–380 | 新数据平均 21 步（多步下降） |
| 真机 ID1 | 480–510 | 更多手调数据 |
| 成功率 | 30–50% | 两者改善叠加 |

---

## 联系上下文

**前序任务**：
- v3（214 集）：首次加入 ID1 输入/输出，ID1 MAE 185
- v4（284 集）：补 ID1 手调数据，ID1 MAE 降到 130（−30%）
- v4 真机测试：发现 ID5 下降不够（416）、ID1 闭合量不足（384）

**本次任务（v5）**：
- 补 55 集"多步接近"轨迹（平均 21 步 vs 14.6）
- ID1 手调占比从 36% → 46%
- 预期 ID5 能到 350–380，ID1 能到 480–510

**下一任务**（v6 或其他）：
- 如果 v5 成功率达 30–50%：部署使用，积累在线数据
- 如果仍不够：考虑改模型（Diffusion Policy / Transformer）或补更多数据（400+ 集）

---

## 快速检查清单

训练前：
- [ ] 本地数据 build_dataset：339 集 / 5311 转移
- [ ] `/tmp/episodes_full_v5.tar.gz` 存在且 403 MB
- [ ] 代理已清除：`env | grep -i proxy` 只显示 no_proxy

上传后：
- [ ] 服务器 index.csv：340 行
- [ ] 服务器 episodes 目录：340 个子目录
- [ ] 服务器图片数：约 4750 张

训练中：
- [ ] 第一行显示 `episodes train 289`（不是 243）
- [ ] `transitions 4663`（不是 3808）

训练完成：
- [ ] v5_eval chosen_epoch：120–150
- [ ] v5_eval ID1 MAE：80–100
- [ ] v5_eval gate：PASS
- [ ] v5_all 已用最佳轮数训练

测试前：
- [ ] 模型已下载到本地 `models/v5_all_$(date +%Y%m%d)/`
- [ ] run_v2.py 已更新（包含 ID1 > 470 触发条件）

---

**最后更新**：2026-11-08 06:51  
**下一步操作员**：从第 1 步开始执行（清除代理 → 上传 → 训练 → 测试）
