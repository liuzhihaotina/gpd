# 云端训练流程指南

## 准备工作清单

### 本机准备（你操作）

1. **租用云服务器**
   - GPU：1x 4090 或 A6000（24GB VRAM 足够）
   - 系统：Ubuntu 20.04/22.04
   - 存储：≥50GB（数据 + 模型）
   - 按小时计费即可（训练 2–4 h）

2. **配置 SSH 免密登录**
   ```bash
   # 本机生成密钥（如已有则跳过）
   ssh-keygen -t ed25519 -C "your_email@example.com"
   
   # 查看公钥
   cat ~/.ssh/id_ed25519.pub
   
   # 复制公钥内容，添加到远程服务器
   # 远程服务器执行：
   echo "<公钥内容>" >> ~/.ssh/authorized_keys
   
   # 本机测试连接
   ssh user@<远程IP>
   ```

3. **告知远程服务器信息**
   ```
   IP: <服务器外网IP>
   用户名: <你的用户名>
   SSH 端口: <默认 22 或自定义>
   ```

---

## 流程 A：完全自动化（推荐）

### 步骤 1：本机打包数据（已完成）

```bash
cd /ws/tools/diffusion_grasp
ls -lh converted_episodes_101.tar.gz
# 408M  converted_episodes_101.tar.gz
```

### 步骤 2：Agent 自动化操作

**你只需告诉我**：
```
远程服务器已就绪，IP=<xxx>, 用户名=<xxx>
```

**我会自动执行**：
1. SSH 连接远程服务器
2. 安装依赖（PyTorch + Diffusion Policy）
3. 上传训练数据（`scp` 或 `rsync`）
4. 克隆并适配 Diffusion Policy 代码
5. 启动训练（后台运行，可断开）
6. 训练完成后下载模型到本机
7. 清理远程临时文件

**时间估算**：
- 环境配置：20 min
- 数据上传：5 min（取决于带宽）
- 训练：2–4 h
- 模型下载：1 min
- **总计：2.5–4.5 h**

---

## 流程 B：分步手动（备选）

### 阶段 1：环境配置（Agent 操作）

```bash
# SSH 到远程服务器
ssh user@<远程IP>

# 检查 GPU
nvidia-smi

# 安装 Miniconda（如无）
wget https://repo.anaconda.com/miniconda/Miniconda3-latest-Linux-x86_64.sh
bash Miniconda3-latest-Linux-x86_64.sh -b -p $HOME/miniconda3
~/miniconda3/bin/conda init bash
source ~/.bashrc

# 创建环境
conda create -n diffusion python=3.10 -y
conda activate diffusion

# 安装 PyTorch（CUDA 11.8）
pip install torch torchvision torchaudio --index-url https://download.pytorch.org/whl/cu118

# 克隆 Diffusion Policy
cd ~
git clone https://github.com/real-stanford/diffusion_policy.git
cd diffusion_policy
pip install -e .

# 安装额外依赖
pip install zarr opencv-python tqdm wandb
```

### 阶段 2：数据上传（Agent 操作）

```bash
# 从本机上传（本机执行）
scp /ws/tools/diffusion_grasp/converted_episodes_101.tar.gz \
    user@<远程IP>:~/diffusion_data.tar.gz

# 远程解压
ssh user@<远程IP>
mkdir -p ~/diffusion_data
cd ~/diffusion_data
tar xzf ~/diffusion_data.tar.gz
```

### 阶段 3：适配代码（Agent 操作）

**修改内容**：
1. 动作空间：4 轴（ID3/ID5/ID6/ID1）
2. 观测空间：RGB 图像 + 特征（u/v/w/s）
3. 数据加载器：读取 `steps.jsonl` 格式

**关键文件**（基于 Diffusion Policy 仓库）：
```python
# diffusion_policy/dataset/base_dataset.py
# 需要实现自定义 Dataset 类读取 steps.jsonl

# diffusion_policy/policy/diffusion_unet_lowdim_policy.py  
# 或 diffusion_policy/policy/diffusion_transformer_lowdim_policy.py
# 配置动作维度 = 4

# diffusion_policy/config/train_diffusion_unet_lowdim_workspace.yaml
# 训练超参数
```

### 阶段 4：训练（Agent 操作）

```bash
# 后台训练（可断开 SSH）
cd ~/diffusion_policy
conda activate diffusion
nohup python train.py \
    --config-name=train_diffusion_unet_lowdim_workspace.yaml \
    task.dataset_path=~/diffusion_data/converted \
    > train.log 2>&1 &

# 查看日志
tail -f train.log

# 查看 GPU 使用
watch -n 1 nvidia-smi
```

### 阶段 5：下载模型（Agent 操作）

```bash
# 训练完成后（本机执行）
scp -r user@<远程IP>:~/diffusion_policy/outputs/ \
    /ws/tools/diffusion_grasp/models/

# 或只下载最佳模型
scp user@<远程IP>:~/diffusion_policy/outputs/best_model.ckpt \
    /ws/tools/diffusion_grasp/models/baseline_redblock.ckpt
```

---

## 详细步骤脚本（Agent 执行）

### 脚本 1：远程环境配置

```bash
#!/bin/bash
# remote_setup.sh
set -e

echo "=== 检查 GPU ==="
nvidia-smi

echo "=== 安装 Miniconda（如需要）==="
if ! command -v conda &> /dev/null; then
    wget https://repo.anaconda.com/miniconda/Miniconda3-latest-Linux-x86_64.sh -O /tmp/miniconda.sh
    bash /tmp/miniconda.sh -b -p $HOME/miniconda3
    ~/miniconda3/bin/conda init bash
    source ~/.bashrc
fi

echo "=== 创建环境 ==="
conda create -n diffusion python=3.10 -y || true
conda activate diffusion

echo "=== 安装 PyTorch ==="
pip install torch torchvision --index-url https://download.pytorch.org/whl/cu118

echo "=== 克隆 Diffusion Policy ==="
cd ~
if [ ! -d "diffusion_policy" ]; then
    git clone https://github.com/real-stanford/diffusion_policy.git
fi
cd diffusion_policy
pip install -e .

echo "=== 安装依赖 ==="
pip install zarr opencv-python tqdm wandb

echo "=== 环境就绪 ==="
conda info
nvidia-smi
```

### 脚本 2：适配数据加载器

```python
# custom_dataset.py
import json
import numpy as np
from pathlib import Path
from torch.utils.data import Dataset
from PIL import Image

class DiffusionGraspDataset(Dataset):
    """Load converted episodes for Diffusion Policy."""
    
    def __init__(self, data_root, horizon=8):
        self.data_root = Path(data_root)
        self.horizon = horizon
        
        # Find all episodes
        self.episodes = sorted(self.data_root.rglob('ep_*/steps.jsonl'))
        
        # Load episodes
        self.data = []
        for ep_file in self.episodes:
            ep_dir = ep_file.parent
            label_file = ep_dir / 'label.json'
            
            # Skip failed episodes
            if label_file.exists():
                label = json.loads(label_file.read_text())
                if not label.get('success', False):
                    continue
            
            # Load steps
            steps = [json.loads(line) for line in ep_file.read_text().strip().split('\n')]
            
            # Skip episodes that are too short
            if len(steps) < self.horizon:
                continue
            
            self.data.append({'dir': ep_dir, 'steps': steps})
        
        print(f"Loaded {len(self.data)} episodes")
    
    def __len__(self):
        return sum(len(ep['steps']) - self.horizon for ep in self.data)
    
    def __getitem__(self, idx):
        # Find episode and step
        for ep in self.data:
            n_samples = len(ep['steps']) - self.horizon
            if idx < n_samples:
                start_idx = idx
                break
            idx -= n_samples
        
        # Extract horizon
        obs_steps = ep['steps'][start_idx:start_idx + 1]  # Current observation
        action_steps = ep['steps'][start_idx:start_idx + self.horizon]
        
        # Load image
        obs = obs_steps[0]
        img_path = ep['dir'] / 'frames' / obs['frame']
        image = np.array(Image.open(img_path).convert('RGB'))
        
        # Extract actions
        actions = []
        for step in action_steps:
            if step['action'] is None:
                actions.append([0, 0, 0, 0])
            else:
                act = step['action']
                actions.append([
                    act.get('3', 0),  # ID3 height
                    act.get('5', 0),  # ID5 depth
                    act.get('6', 0),  # ID6 lateral
                    act.get('1', 0),  # ID1 gripper
                ])
        actions = np.array(actions, dtype=np.float32)
        
        return {
            'obs': {'image': image},
            'action': actions,
        }
```

### 脚本 3：训练启动

```bash
#!/bin/bash
# start_training.sh
set -e

cd ~/diffusion_policy
conda activate diffusion

# Config
DATA_PATH=~/diffusion_data/converted
OUTPUT_DIR=~/diffusion_outputs
BATCH_SIZE=256
EPOCHS=200

echo "=== Starting training ==="
echo "Data: $DATA_PATH"
echo "Output: $OUTPUT_DIR"

python train.py \
    --config-name=train_diffusion_unet_lowdim_workspace.yaml \
    task.dataset_path=$DATA_PATH \
    training.batch_size=$BATCH_SIZE \
    training.num_epochs=$EPOCHS \
    training.output_dir=$OUTPUT_DIR \
    hydra.run.dir=$OUTPUT_DIR \
    > train.log 2>&1

echo "=== Training complete ==="
ls -lh $OUTPUT_DIR/
```

---

## 训练配置参数

### 推荐配置

```yaml
# Diffusion Policy 超参数
model:
  obs_dim: 7  # image features (u, v, w, s, du, dv, status)
  action_dim: 4  # ID3, ID5, ID6, ID1
  horizon: 8  # 预测未来 8 步
  
training:
  batch_size: 256
  num_epochs: 200
  learning_rate: 1e-4
  warmup_steps: 500
  
dataset:
  train_ratio: 0.9
  val_ratio: 0.1
  image_size: [224, 224]
```

### 验收指标

- **Loss**：验证集 MSE < 5 pulse/step
- **时间**：2–4 h（100k steps）
- **模型大小**：~100 MB

---

## 本机部署（训练完成后）

### 步骤 1：下载模型

```bash
cd /ws/tools/diffusion_grasp
mkdir -p models
scp user@<远程IP>:~/diffusion_outputs/best_model.ckpt \
    models/baseline_redblock.ckpt
```

### 步骤 2：CPU 推理脚本

```python
# scripts/deploy_policy.py
import torch
import sys
sys.path.insert(0, '/ws/tools/pure_vision_grasp/scripts')
from step_client import StepChannel

# Load model
model = torch.load('models/baseline_redblock.ckpt', map_location='cpu')
model.eval()

# Connect to robot
channel = StepChannel()

# Control loop
for step in range(20):
    # Get observation
    state = channel.call({'cmd': 'state'})
    features = channel.call({'cmd': 'features'})
    
    # Prepare input
    obs = {
        'axes': state['axes'],
        'u': features.get('u', 0),
        'w': features.get('w', 0),
        # ... more features
    }
    
    # Predict action
    with torch.no_grad():
        actions = model(obs)  # Shape: [horizon, 4]
    
    # Execute first action
    action = {
        '3': int(actions[0, 0]),
        '5': int(actions[0, 1]),
        '6': int(actions[0, 2]),
        '1': int(actions[0, 3]),
    }
    
    channel.call({'cmd': 'apply', 'deltas': action})
    print(f"[{step}] Action: {action}")
```

---

## 成本估算

| 项 | 规格 | 价格（参考） |
|---|---|---|
| GPU 实例 | 4090 × 4 h | ¥10–20/h × 4 = ¥40–80 |
| 存储 | 50 GB | ¥0–5 |
| 带宽 | 上传 0.4GB + 下载 0.1GB | ¥0–1 |
| **总计** | | **¥40–90** |

---

## 故障排查

### 问题 1：CUDA OOM（显存不足）

**解决**：减小 batch_size
```bash
# 从 256 降到 128
training.batch_size=128
```

### 问题 2：数据加载慢

**解决**：启用多进程
```bash
dataloader.num_workers=4
```

### 问题 3：SSH 断开训练中断

**解决**：用 `tmux` 或 `nohup`
```bash
tmux new -s train
conda activate diffusion
python train.py ...
# Ctrl+B, D 断开会话
# 重新连接：tmux attach -t train
```

---

## 快速检查清单

### 训练前
- [ ] 远程服务器可 SSH 免密登录
- [ ] GPU 可用（`nvidia-smi`）
- [ ] 数据包上传完成（408 MB）
- [ ] 环境配置完成（PyTorch + Diffusion Policy）

### 训练中
- [ ] GPU 利用率 >80%
- [ ] Loss 下降趋势正常
- [ ] 无 OOM 错误

### 训练后
- [ ] 模型文件下载到本机
- [ ] 清理远程临时文件
- [ ] 关闭云服务器实例（省钱）

---

## 时间线（推荐）

| 时间 | 你的操作 | Agent 操作 |
|---|---|---|
| **T+0 min** | 租用服务器，配置 SSH | 等待 |
| **T+5 min** | 告知服务器信息 | 开始自动化 |
| **T+25 min** | （可离开） | 环境配置 + 数据上传 |
| **T+30 min** | | 开始训练（后台） |
| **T+2.5 h** | | 训练完成 |
| **T+3 h** | | 模型下载 + 清理 |
| **T+3 h** | 确认模型到本机 | 完成 |

---

**准备好后告诉我服务器信息，我会自动化执行全流程。**
