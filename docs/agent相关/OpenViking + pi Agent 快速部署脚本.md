# OpenViking + pi Agent 快速部署脚本

## 一键部署（笔记本 Ubuntu）

### 完整自动化脚本

创建并运行以下脚本：

```bash
#!/bin/bash
# 文件名：deploy_openviking.sh
# 用途：在 Ubuntu 笔记本上一键部署 OpenViking + pi Agent

set -e  # 遇到错误立即退出

echo "==================================="
echo "OpenViking + pi Agent 自动部署"
echo "==================================="

# 检查依赖
echo "[1/6] 检查依赖..."
command -v python3 >/dev/null 2>&1 || { echo "❌ 需要 Python 3.10+"; exit 1; }
command -v node >/dev/null 2>&1 || { echo "❌ 需要 Node.js"; exit 1; }
command -v npm >/dev/null 2>&1 || { echo "❌ 需要 npm"; exit 1; }
command -v git >/dev/null 2>&1 || { echo "❌ 需要 git"; exit 1; }
echo "✓ 依赖检查通过"

# 安装 OpenViking
echo "[2/6] 安装 OpenViking..."
if command -v openviking-server >/dev/null 2>&1; then
    echo "✓ OpenViking 已安装，跳过"
else
    pip install openviking --upgrade
    echo "✓ OpenViking 安装完成"
fi

# 初始化 OpenViking（如果未配置）
echo "[3/6] 配置 OpenViking..."
if [ -f ~/.openviking/ov.conf ]; then
    echo "✓ OpenViking 已配置，跳过"
else
    echo "请按照向导完成配置："
    openviking-server init
fi

# 验证配置
openviking-server doctor || { echo "❌ 配置验证失败"; exit 1; }

# 安装 pi Agent
echo "[4/6] 安装 pi Agent..."
if command -v pi >/dev/null 2>&1; then
    echo "✓ pi Agent 已安装，跳过"
else
    npm i -g @earendil-works/pi-coding-agent
    echo "✓ pi Agent 安装完成"
fi

# 安装 OpenViking 扩展
echo "[5/6] 安装 OpenViking 扩展..."
if [ -d ~/.pi/agent/extensions/openviking ]; then
    echo "⚠️  扩展已存在，是否重新安装？(y/n)"
    read -r response
    if [[ "$response" =~ ^[Yy]$ ]]; then
        bash <(curl -fsSL https://raw.githubusercontent.com/volcengine/OpenViking/main/examples/memory-plugin-shared/install.sh) --harness pi
    fi
else
    bash <(curl -fsSL https://raw.githubusercontent.com/volcengine/OpenViking/main/examples/memory-plugin-shared/install.sh) --harness pi
fi
echo "✓ 扩展安装完成"

# 启动 OpenViking Server（后台）
echo "[6/6] 启动 OpenViking Server..."
if pgrep -f "openviking-server" > /dev/null; then
    echo "✓ OpenViking Server 已运行"
else
    nohup openviking-server > ~/openviking.log 2>&1 &
    sleep 3
    echo "✓ OpenViking Server 已启动（后台）"
fi

# 验证连接
echo ""
echo "验证安装..."
if curl -s http://localhost:1933/health | grep -q "ok"; then
    echo "✅ OpenViking Server 运行正常"
else
    echo "❌ Server 连接失败，查看日志：tail -f ~/openviking.log"
    exit 1
fi

echo ""
echo "==================================="
echo "✅ 部署完成！"
echo "==================================="
echo ""
echo "下一步："
echo "1. 启动 pi: pi"
echo "2. 查看状态栏应显示: OV ✓"
echo "3. 导入项目资源（可选）："
echo "   ovcli resource add ~/项目路径 --name '项目名'"
echo ""
echo "常用命令："
echo "- 查看日志: tail -f ~/openviking.log"
echo "- 续跑会话: pi -c"
echo "- 查看状态: /viking status（在 pi 中）"
echo "- 搜索记忆: ovcli search '查询内容'"
echo ""
```

### 使用方法

```bash
# 1. 保存脚本
nano deploy_openviking.sh

# 2. 添加执行权限
chmod +x deploy_openviking.sh

# 3. 运行
./deploy_openviking.sh
```

---

## 分步手动部署

如果自动脚本遇到问题，可以手动执行：

### Step 1: 安装 OpenViking

```bash
pip install openviking --upgrade
```

### Step 2: 初始化配置

```bash
openviking-server init
```

**交互式配置建议：**

```
? Select embedding provider:
  → sentence-transformers  # 本地免费

? Select model:
  → bge-small-zh  # 中文优化，200MB

? Select LLM provider:
  → openai  # 需要 API key
  或 → ollama  # 本地模型

? API Key:
  sk-...  # 如果选择云端服务
```

### Step 3: 验证配置

```bash
openviking-server doctor
```

### Step 4: 启动 Server

```bash
# 前台运行（用于调试）
openviking-server

# 或后台运行（推荐）
nohup openviking-server > ~/openviking.log 2>&1 &

# 验证
curl http://localhost:1933/health
```

### Step 5: 安装 pi Agent

```bash
npm i -g @earendil-works/pi-coding-agent
pi --version
```

### Step 6: 安装 OpenViking 扩展

```bash
bash <(curl -fsSL https://raw.githubusercontent.com/volcengine/OpenViking/main/examples/memory-plugin-shared/install.sh) --harness pi
```

**国内网络使用镜像：**
```bash
bash <(curl -fsSL https://ovrelease.tos-cn-beijing.volces.com/memory-plugin-shared/install.sh)
```

### Step 7: 验证安装

```bash
# 启动 pi
pi

# 应该看到底部状态栏：
# OV ✓ session:xxxxx synced:0 pending:0
```

---

## 导入项目资源

### 导入机械臂项目

```bash
# 方式 1：通过 CLI
ovcli resource add ~/机械臂项目/ros2_ws/src \
  --name "机械臂代码" \
  --description "ROS2 工作空间源码" \
  --type code

# 方式 2：通过配置文件
cat > /tmp/resource_config.yaml << EOF
name: 机械臂代码
path: ~/机械臂项目/ros2_ws/src
type: code
exclude:
  - "*.pyc"
  - "build/"
  - "install/"
  - "log/"
EOF

ovcli resource add --config /tmp/resource_config.yaml

# 验证导入
ovcli resource list
```

### 导入技术笔记

```bash
ovcli resource add ~/docs \
  --name "技术笔记" \
  --description "个人知识库" \
  --type document \
  --include "*.md"

# 或分别导入各个目录
ovcli resource add ~/docs/linux --name "Linux笔记"
ovcli resource add ~/docs/树莓派 --name "树莓派笔记"
```

### 测试检索

```bash
# 搜索测试
ovcli search "Docker X11 显示" --limit 5

# 查看具体内容
ovcli resource read viking://resource/技术笔记/linux/某文件.md
```

---

## 系统服务配置（可选）

如果希望 OpenViking Server 开机自启：

### 创建 systemd 服务

```bash
# 创建服务文件
sudo nano /etc/systemd/system/openviking.service
```

**服务配置：**

```ini
[Unit]
Description=OpenViking Context Database Server
After=network.target

[Service]
Type=simple
User=你的用户名
WorkingDirectory=/home/你的用户名
Environment="PATH=/usr/local/bin:/usr/bin:/bin"
ExecStart=/usr/local/bin/openviking-server
Restart=on-failure
RestartSec=10
StandardOutput=append:/home/你的用户名/openviking.log
StandardError=append:/home/你的用户名/openviking.log

[Install]
WantedBy=multi-user.target
```

### 启用服务

```bash
# 重载 systemd
sudo systemctl daemon-reload

# 启用开机自启
sudo systemctl enable openviking

# 启动服务
sudo systemctl start openviking

# 查看状态
sudo systemctl status openviking

# 查看日志
journalctl -u openviking -f
```

---

## 快速测试脚本

### 验证部署效果

```bash
#!/bin/bash
# 文件名：test_openviking.sh

echo "OpenViking 功能测试"
echo "==================="

# 测试 1：Server 连接
echo "[测试 1] Server 连接..."
if curl -s http://localhost:1933/health | grep -q "ok"; then
    echo "✅ Server 正常"
else
    echo "❌ Server 连接失败"
    exit 1
fi

# 测试 2：CLI 工具
echo "[测试 2] CLI 工具..."
if ovcli --version > /dev/null 2>&1; then
    echo "✅ CLI 工具正常"
else
    echo "❌ CLI 工具异常"
fi

# 测试 3：资源列表
echo "[测试 3] 资源列表..."
ovcli resource list
echo "✅ 已导入资源数量：$(ovcli resource list | wc -l)"

# 测试 4：搜索功能
echo "[测试 4] 搜索功能..."
ovcli search "测试" --limit 1
echo "✅ 搜索功能正常"

# 测试 5：pi 扩展
echo "[测试 5] pi Agent 扩展..."
if [ -d ~/.pi/agent/extensions/openviking ]; then
    echo "✅ pi 扩展已安装"
else
    echo "❌ pi 扩展未安装"
fi

echo ""
echo "==================="
echo "测试完成"
```

### 使用方法

```bash
chmod +x test_openviking.sh
./test_openviking.sh
```

---

## 卸载脚本（如果需要）

```bash
#!/bin/bash
# 文件名：uninstall_openviking.sh

echo "卸载 OpenViking + pi Agent"
echo "========================="

read -p "确认卸载？(y/n) " -n 1 -r
echo
if [[ ! $REPLY =~ ^[Yy]$ ]]; then
    exit 1
fi

# 停止 server
echo "停止 OpenViking Server..."
pkill -f openviking-server

# 卸载 Python 包
echo "卸载 OpenViking..."
pip uninstall openviking -y

# 删除配置和数据
echo "删除配置和数据..."
read -p "是否删除所有数据（包括记忆）？(y/n) " -n 1 -r
echo
if [[ $REPLY =~ ^[Yy]$ ]]; then
    rm -rf ~/.openviking
    echo "✓ 数据已删除"
fi

# 卸载 pi 扩展
echo "卸载 pi 扩展..."
rm -rf ~/.pi/agent/extensions/openviking

# 卸载 pi agent
read -p "是否卸载 pi Agent？(y/n) " -n 1 -r
echo
if [[ $REPLY =~ ^[Yy]$ ]]; then
    npm uninstall -g @earendil-works/pi-coding-agent
    echo "✓ pi Agent 已卸载"
fi

echo ""
echo "卸载完成"
```

---

## 常见问题快速修复

### Q1: pip install 失败

```bash
# 升级 pip
python3 -m pip install --upgrade pip

# 使用国内镜像
pip install openviking -i https://pypi.tuna.tsinghua.edu.cn/simple

# 或使用 pipx（隔离环境）
pipx install openviking
```

### Q2: npm install 失败

```bash
# 清理缓存
npm cache clean --force

# 使用淘宝镜像
npm config set registry https://registry.npmmirror.com
npm i -g @earendil-works/pi-coding-agent
```

### Q3: 向量模型下载慢

```bash
# 使用 HuggingFace 镜像
export HF_ENDPOINT=https://hf-mirror.com
openviking-server init

# 或直接使用 OpenAI API（不需要下载模型）
# 在 init 时选择 Provider: openai
```

### Q4: Server 启动失败

```bash
# 查看详细错误
openviking-server --debug

# 检查端口占用
netstat -tlnp | grep 1933

# 清理旧进程
pkill -9 -f openviking-server

# 重新初始化
rm -rf ~/.openviking
openviking-server init
```

### Q5: pi 扩展未加载

```bash
# 验证扩展位置
ls -la ~/.pi/agent/extensions/openviking

# 重新注册
pi install ~/.pi/agent/extensions/openviking

# 查看已安装扩展
pi list
```

---

## 环境变量配置（可选）

### 添加到 ~/.bashrc

```bash
# OpenViking 配置
export OPENVIKING_ENDPOINT=http://localhost:1933
export OPENVIKING_LOG_LEVEL=INFO

# HuggingFace 镜像（国内加速）
export HF_ENDPOINT=https://hf-mirror.com

# 调试模式（排查问题时启用）
# export OV_DEBUG_LOG=/tmp/ov-pi.log

# 应用配置
source ~/.bashrc
```

---

## 总结

### 最小化部署（5 分钟）

```bash
pip install openviking --upgrade
openviking-server init  # 选择默认配置
openviking-server &
npm i -g @earendil-works/pi-coding-agent
bash <(curl -fsSL ...) --harness pi
pi
```

### 完整部署（15 分钟）

```bash
# 运行自动化脚本
./deploy_openviking.sh

# 导入项目资源
ovcli resource add ~/项目路径

# 测试功能
./test_openviking.sh
```

### 关键验证点

✅ `curl http://localhost:1933/health` 返回 `{"status":"ok"}`  
✅ `pi` 启动后状态栏显示 `OV ✓`  
✅ `ovcli search "测试"` 能返回结果  
✅ 在 pi 中执行 `/viking status` 显示会话信息  
