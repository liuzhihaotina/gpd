# 下一步行动（等你租好服务器）

## 你的操作

### 1. 租用云服务器

**推荐配置**：
- GPU：1× 4090（24GB）或 A6000
- 系统：Ubuntu 20.04/22.04
- 存储：≥50 GB
- 时长：按小时（训练 2–4 h 即可）

**推荐平台**（参考）：
- AutoDL（国内，便宜）
- AnyGPU
- 阿里云 PAI-DSW
- 腾讯云 TI

**预估成本**：¥40–90

---

### 2. 配置 SSH 免密登录

**详细步骤见**：`docs/服务器登录.md`

**快速版本**：
```bash
# 查看公钥
cat ~/.ssh/id_ed25519.pub  # 或 id_rsa.pub

# 复制公钥，登录服务器后执行：
echo "<公钥内容>" >> ~/.ssh/authorized_keys

# 测试连接（无需密码即成功）
ssh user@<IP>
```

---

### 3. 告诉 Agent 服务器信息

**格式**：
```
远程服务器就绪，可以开始了
IP: 123.45.67.89
用户名: root
SSH 端口: 22（默认）
```

**或简短版本**：
```
服务器好了，root@123.45.67.89
```

---

## Agent 自动化操作

收到信息后，我会：

1. **测试连接**（1 min）
   ```bash
   ssh root@123.45.67.89 exit
   ```

2. **环境配置**（20 min）
   - 安装 Miniconda
   - 创建 Python 环境
   - 安装 PyTorch + Diffusion Policy
   - 检查 GPU

3. **上传数据**（5 min）
   ```bash
   scp converted_episodes_101.tar.gz root@123.45.67.89:~/
   ```

4. **启动训练**（后台，2–4 h）
   ```bash
   ssh root@123.45.67.89 'nohup python train.py > train.log 2>&1 &'
   ```

5. **下载模型**（1 min）
   ```bash
   scp root@123.45.67.89:~/model.ckpt models/baseline.ckpt
   ```

6. **清理并关机**
   - 删除远程临时文件
   - 提醒你关闭服务器实例

---

## 快速启动命令

**一键自动化**（我会执行）：
```bash
cd /ws/tools/diffusion_grasp
bash scripts/cloud_train.sh root@123.45.67.89
```

**分步执行**（可选）：
```bash
# 只配置环境
bash scripts/cloud_train.sh root@123.45.67.89 --skip-upload

# 只上传数据
bash scripts/cloud_train.sh root@123.45.67.89 --skip-setup

# 只下载模型（训练完成后）
bash scripts/cloud_train.sh root@123.45.67.89 --download-only
```

---

## 时间线

| 时间 | 状态 | 操作 |
|---|---|---|
| T+0 | 你租好服务器 | 配置 SSH |
| T+5 min | 你告诉我 IP | 我自动化开始 |
| T+25 min | 环境 + 数据就绪 | 训练启动 |
| **T+30 min – T+3 h** | **你可以离开** | **训练后台运行** |
| T+3 h | 训练完成 | 模型下载 |
| T+3 h | 完成 | 你关闭服务器 |

---

## 故障排查

### 问题 1：SSH 连接失败

**检查**：
- IP 地址正确？
- 用户名正确？（通常是 `root` 或 `ubuntu`）
- 防火墙开放 22 端口？
- 公钥已添加到 `~/.ssh/authorized_keys`？

**测试**：
```bash
ssh -v root@<IP>  # -v 显示详细错误
```

---

### 问题 2：GPU 不可用

**检查**：
```bash
ssh root@<IP> nvidia-smi
```

**预期输出**：
```
+-----------------------------------------------------------------------------+
| NVIDIA-SMI 525.xx       Driver Version: 525.xx       CUDA Version: 12.0   |
|-------------------------------+----------------------+----------------------+
| GPU  Name        Persistence-M| Bus-Id        Disp.A | Volatile Uncorr. ECC |
|   0  NVIDIA GeForce RTX 4090 Off  | 00000000:01:00.0 Off |                  N/A |
```

如果失败，重新选择带 GPU 的实例。

---

### 问题 3：训练太慢

**原因**：batch_size 太大或数据太多

**解决**：
```bash
# 降低 batch_size
ssh root@<IP>
cd ~/diffusion_policy
# 修改配置文件 training.batch_size: 128 -> 64
```

---

## 当前状态

- ✅ 遥操作接口就绪
- ✅ 101 集数据已转换并打包（408 MB）
- ✅ 云端训练脚本就绪
- ⏳ **等待：你租好服务器并配置 SSH**

---

**准备好后直接告诉我服务器信息即可。**
