# RTX 5090 训练环境配置（已解决）

> 状态：**已解决并验证**（2026-11-07）。原 `RuntimeError: CUDA error: no kernel image is available for execution on the device` 已消除，
> v3 两个模型已在 5090 上训练完成。

---

## 一、服务器实际配置

### 1.1 硬件与系统

| 项目 | 实际值 | 备注 |
|---|---|---|
| GPU | NVIDIA GeForce RTX 5090 **32GB** | 空载 0%，29℃，575W 上限 |
| 计算能力 | **sm_120**（Blackwell，capability 12.0） | 必须用 `+cu128` 及以上构建 |
| 驱动 | **595.71.05 / CUDA 13.2** | 远新于所需，向前兼容 cu128 运行时 |
| CPU | **25 核**（cgroup `cpu.max` 2500000/100000） | `nproc` 显示 208 是宿主核数，不可信 |
| 内存 | **90GB**（cgroup `memory.max` = 96.6GB） | `free -g` 显示 754GB 也是宿主值 |
| 系统 | Ubuntu 22.04.5 LTS，glibc 2.35 | `manylinux_2_28` 轮子可用 |
| 登录 | `ssh -p 14354 root@connect.bjb2.seetacloud.com` | 已配置免密 |

判断真实配额要读 cgroup，不能读 `nproc` / `free`：

```bash
cat /sys/fs/cgroup/memory.max    # 96636764160 -> 90G
cat /sys/fs/cgroup/cpu.max       # 2500000 100000 -> 25 核
```

### 1.2 磁盘配置（关键）

| 盘 | 设备/挂载点 | 容量 | 当前占用 | 用途 |
|---|---|---|---|---|
| **系统盘** | `overlay` → `/`（即 `/root`） | **30GB** | 9.2GB 已用，**21GB 可用（31%）** | conda 环境、代码、当前数据集 |
| **数据盘** | `/dev/md0` → `/root/autodl-tmp` | **50GB** | 4.3GB 已用，**46GB 可用（9%）** | 基本空置（只有 `.autodl`、`pack`） |

系统盘空间分布（实测）：

```
/root/miniconda3   13G      # base + diffusion 环境（torch 全套约 7G）
/root/dg          392M      # data/episodes 302M + models 88M + scripts
/root/.cache      996M      # 主要是 torch hub 的 resnet18 权重 + pip 残余
--------------------------------
合计约 14G，其余是系统与镜像本身
```

**磁盘上的两个经验教训：**

1. **安装 torch 全套时缓存会翻倍占空间。** 本次 `torch+cu128` 的 wheel 加 nvidia 运行时包总量约 7G，
   pip 的下载缓存 `~/.cache/pip` 峰值到 **15GB**，系统盘一度只剩 3.2G（90%）。
   装完立刻 `pip cache purge` 清掉 15GB，回到 21G 可用。
   以后装大包建议直接加 `--no-cache-dir`。
2. **数据盘 50G 一直空着，数据集却放在系统盘。** 现在 `~/dg/data/episodes`（302M）在系统盘，
   以后集数继续涨、或要放多个模型版本时，建议把数据集和 models 迁到 `/root/autodl-tmp/dg/`，
   再用软链接接回来：

   ```bash
   mkdir -p /root/autodl-tmp/dg
   mv /root/dg/data /root/dg/models /root/autodl-tmp/dg/
   ln -s /root/autodl-tmp/dg/data   /root/dg/data
   ln -s /root/autodl-tmp/dg/models /root/dg/models
   ```

   这样 conda 环境留在系统盘（镜像盘重建时本来就该重装），数据落在数据盘，重装环境不丢数据。

### 1.3 conda 环境现状

| 项目 | 值 |
|---|---|
| conda | 24.4.0，`/root/miniconda3` |
| base | Python 3.12.3，pip 24.0 |
| `diffusion` 环境 | **Python 3.10.22**，pip 26.2.2（可用，不是文档里说的"pip 也没了"） |
| 镜像源 | pip → `http://mirrors.aliyun.com/pypi/simple`；conda → 清华 tuna |

`diffusion` 环境实际是"空壳"（只剩 pip/setuptools/wheel/packaging），**不需要删除重建**，直接往里装即可。

### 1.4 网络实测（之前反复超时的真因）

| 源 | 速度 |
|---|---|
| 阿里云 PyPI 镜像 | **6 – 14 MB/s** ✅ |
| 阿里云 `pytorch-wheels/cu128` | **6 MB/s** ✅ |
| `download.pytorch.org` 官方源 | **17 KB/s** ❌（820MB 的 torch 要 13 小时） |
| 上海交大 pytorch-wheels | 27 KB/s ❌ |
| 南京大学 pytorch-wheels | 404 ❌ |

**结论：所有 pytorch 二进制都走阿里云镜像，绝不能碰官方源。**

---

## 二、根因（原文档判断需要纠正）

### 2.1 真实原因

不是"PyTorch 稳定版最高只到 sm_90"，而是**装错了 CUDA 构建**：

```
之前装的 torch 2.7.1+cu118   → arch_list 里根本没有 sm_120
之前试的 nightly+cu126       → 从 PyPI 混装 nvidia-cusolver 导致版本冲突
```

`torch.cuda.get_arch_list()` 决定这个 wheel 里编译了哪些架构的内核。
cu118 构建的列表是 `sm_37/50/60/70/75/80/86/90`，5090 要的 sm_120 不在里面 → `no kernel image`。

### 2.2 纠错要点

- **sm_120 从 `torch 2.7.0+cu128` 起在官方稳定版 wheel 里就支持了**，不需要 nightly，也不用等。
- 只要整套（torch + torchvision + nvidia 运行时）都来自同一个 `cuXXX` 二进制索引，就不会有依赖冲突；
  冲突是"torch 用 A 源、nvidia 包用 B 源"混装造成的。
- 驱动 595 / CUDA 13.2 支持 cu128 运行时，完全不用动驱动。

---

## 三、已验证的配置步骤（可原样复制）

```bash
# 1. 用阿里云 pytorch-wheels 目录做 --find-links（它是目录页，不是 PEP503 索引，
#    用 --index-url 会报 "No matching distribution"）
~/miniconda3/envs/diffusion/bin/pip install \
    --find-links https://mirrors.aliyun.com/pytorch-wheels/cu128/ \
    --no-cache-dir \
    "torch==2.11.0+cu128" "torchvision==0.26.0+cu128" \
    numpy pillow

# 2. 清缓存（如果没加 --no-cache-dir）
~/miniconda3/envs/diffusion/bin/pip cache purge

# 3. 验证
~/miniconda3/envs/diffusion/bin/python -c "
import torch
print(torch.__version__, torch.version.cuda)
print(torch.cuda.get_device_capability())   # 期望 (12, 0)
print(torch.cuda.get_arch_list())           # 必须包含 sm_120
"
```

**版本配对**：torch 2.11.0 ↔ torchvision 0.26.0（torchvision 必须同 cu 变体，否则 ABI 不匹配）。
阿里云 cu128 目录里 cp310 可选到 torch 2.11.0 / torchvision 0.26.0；cu130 目录有更新的 2.14.1，如需要可换。

**ImageNet 权重不用下载**：`~/.cache/torch/hub/checkpoints/resnet18-f37072fd.pth`（46.8MB）已在缓存里，
`train_v2.py` 的 `init_imagenet()` 会直接命中，不会去走 17KB/s 的官方源。

---

## 四、验证结果（2026-11-07 实测）

```
torch        2.11.0+cu128
torchvision  0.26.0+cu128
cuda build   12.8
capability   (12, 0)
arch_list    ['sm_75','sm_80','sm_86','sm_90','sm_100','sm_120']   ← 含 sm_120
4096x4096 matmul  正常
resnet18 前向     正常
```

smoke test（`--epochs 2 --limit 30`）：23 集训练 / 7 集验证，`pretrained: true`，正常收敛。
**原来那句 `no kernel image is available` 不再出现。**

---

## 五、v3 训练结果（已在 5090 上完成）

| 模型 | 数据 | transitions | epochs | 耗时 | chosen_epoch | gate |
|---|---|---|---|---|---|---|
| `models/v3_eval` | 173 训练 / 8 验证 / 33 holdout | 2333 | 150 | **329s** | 55 | **PASS** |
| `models/v3_all` | 全部 214 集 | 2721 | 150 | **391s** | 150 | —（无 holdout） |

v3_eval holdout 指标：

```
net ID6 MAE：model 55.3   mean 75.9   law 8.7   -> gate PASS
             （比均值基线好 20.6，但仍明显差于 law 基线）
net ID1 MAE：model 184.9  mean 40.5              -> 比均值基线差 144，ID1 没学出来
val transition RMSE（model vs 均值基线）：
  ID1 40.3/44.2  ID2 17.8/17.7  ID3 18.4/20.6  ID4 15.3/15.4  ID5 15.4/21.4  ID6 7.5/10.3
holdout transition RMSE（model vs 均值基线）：
  ID1 78.3/100.8 ID2 22.6/24.6  ID3 34.4/49.1  ID4 25.0/34.2  ID5 39.6/58.8  ID6 22.9/27.6
```

产物：`~/dg/models/v3_eval/{model.pth,report.json}`（44MB）、`~/dg/models/v3_all/{model.pth,report.json}`。

**待判读的两个信号：**
- ID6（自动闭爪）方向学对了，但幅度偏保守：真实 -93 只预测 -14、真实 +63 只预测 +21。
- **ID1（手调闭爪）几乎完全没学到**，MAE 184.9 远差于均值基线 40.5，个别样本偏差到 +921。
  下一轮要么给 ID1 补数据，要么训练时给 ID1 单独加权 / 分开输出头。

---

## 六、当前数据与文件状态

**服务器 `connect.bjb2.seetacloud.com:14354`**
- `~/dg/data/episodes/`：目录 216 个（训练实际用 214 集），302MB，含 2035 张图
- `~/dg/scripts/`：`train_v2.py`、`policy_v2.py`、`bc_model.py`、`build_dataset.py`、`detector.py`、`detect_server.py`
- `~/dg/models/`：`v2_eval`(87集旧数据)、`v2_all`、`v3_eval`、`v3_all`，共 175MB
- 日志：`~/dg/v2_eval.log`、`v2_all.log`、`v3_eval.log`、`v3_all.log`

**上位机-ubuntu机器（不是本机）`/ws/tools/diffusion_grasp`**
- `data/episodes/`：214 集完整数据（index.csv, excluded.csv, 2935 张图）
- 训练脚本：`scripts/train_v2.py` 等（最新版，含 ID1 支持）
- 已有模型：`models/v2_eval_20261101/`、`models/v2_all_20261101/`

---

## 七、下一步

1. 把 `models/v3_all/model.pth`（部署版）传到上位机-ubuntu 机器，替换/并列放入 `models/`。
   ```bash
   scp -P 14354 root@connect.bjb2.seetacloud.com:~/dg/models/v3_all/model.pth .
   ```
2. 上真机跑 `run_v2.py`，重点看 ID1 手调闭爪的表现（数据上它是短板）。
3. 根据真机效果决定：补 ID1 数据 / 调 ID1 损失权重 / 维持 v2 模型先用。

**联系上下文**
- 前序任务：已完成 214 集多物体数据采集、ID1 输入输出改造、数据重建
- 本次任务：修复 5090 训练环境 → **已完成**；训练 v3（eval + all）→ **已完成**
- 下一任务：模型上真机测试（`run_v2.py`）
