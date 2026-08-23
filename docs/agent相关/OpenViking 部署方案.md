# OpenViking 部署方案

## 架构设计

### 职责分离

```
┌─────────────────────────────┐
│  开发笔记本（Ubuntu）        │
│                             │
│  你 ←→ pi agent             │
│         ↓                   │
│    OpenViking Server        │
│    (长对话记忆、代码检索)    │
│         ↓                   │
│    ~/机械臂项目/            │
│         ↓                   │
│    git push                 │
└──────────────┬──────────────┘
               │
┌──────────────▼──────────────┐
│  机械臂设备（边缘）          │
│                             │
│  git pull                   │
│      ↓                      │
│  ros2 launch ...            │
│      ↓                      │
│  观察结果、收集日志          │
│                             │
│  ❌ 不安装 agent            │
│  ❌ 不安装 OpenViking       │
└─────────────────────────────┘
```

**核心理念：**
- **笔记本 = 大脑**：思考、编码、调试、记忆
- **机械臂 = 手**：执行、验证、反馈
- 边缘设备保持纯净，资源全留给 ROS2 runtime

---

## 资源需求

### 笔记本端（Server + Client）

**硬件要求：**
- 内存：8GB+（OpenViking 占用 ~1.5GB）
- 存储：2GB 可用空间
- CPU：双核以上

**软件依赖：**
- Python 3.10+
- Node.js 16+
- Git

**资源占用：**
```
内存：~1.5GB
  - openviking-server: ~800MB
  - 向量模型: ~200MB
  - 向量索引: ~300MB
  - pi agent: ~200MB

存储：~1-2GB
  - OpenViking: ~500MB
  - 向量索引: ~500MB
  - pi agent: ~50MB

CPU：空闲 <2%，检索时短时 20-30%
```

### 机械臂端（无需部署）

**额外占用：零**

只需要现有的：
- ROS2 环境
- Git
- Python/Bash

---

## 部署步骤（仅笔记本）

### Step 1: 安装 OpenViking Server

```bash
# 1. 安装
pip install openviking --upgrade

# 2. 初始化（交互式向导）
openviking-server init

# 配置选择：
# Provider: sentence-transformers（本地，免费）
# Model: bge-small-zh（中文优化，~200MB）
# 或者：openai（云端，需 API key，效果更好）

# 3. 验证配置
openviking-server doctor

# 4. 启动 server
openviking-server

# 或后台运行：
nohup openviking-server > ~/openviking.log 2>&1 &

# 5. 验证运行
curl http://localhost:1933/health
# 预期输出：{"status":"ok"}
```

### Step 2: 安装 pi Agent + OpenViking 扩展

```bash
# 1. 安装 pi coding agent
npm i -g @earendil-works/pi-coding-agent

# 2. 验证安装
pi --version

# 3. 安装 OpenViking 扩展
bash <(curl -fsSL https://raw.githubusercontent.com/volcengine/OpenViking/main/examples/memory-plugin-shared/install.sh) --harness pi

# 国内镜像（GitHub 访问困难时）：
# bash <(curl -fsSL https://ovrelease.tos-cn-beijing.volces.com/memory-plugin-shared/install.sh)

# 4. 验证扩展
pi list
# 应该看到 extensions/openviking

# 5. 测试连接
pi
# 底部状态栏应显示：OV ✓ ...
```

### Step 3: 导入项目资源（可选）

```bash
# 导入机械臂项目代码
ovcli resource add ~/机械臂项目/ros2_ws/src \
  --name "机械臂代码" \
  --description "ROS2 工作空间源码"

# 导入技术笔记
ovcli resource add ~/docs \
  --name "技术笔记" \
  --description "个人知识库"

# 查看已导入资源
ovcli resource list

# 搜索测试
ovcli search "Docker X11 显示" --limit 3
```

---

## 配置文件

### OpenViking Server 配置

**位置：** `~/.openviking/ov.conf`

```ini
[server]
host = localhost
port = 1933

[embedding]
provider = sentence-transformers
model = bge-small-zh

[llm]
provider = openai
model = gpt-4o-mini
api_key = sk-...
```

### pi 扩展配置

**位置：** `~/.pi/agent/extensions/openviking/config.json`

```json
{
  "scoreThreshold": 0.35,
  "recallTokenBudget": 2000,
  "profileTokenBudget": 10000,
  "resumeContextBudget": 32000,
  "commitTokenThreshold": 20000,
  "commitKeepRecentCount": 10,
  "takeover": {
    "enabled": true,
    "tokenThreshold": 30000,
    "keepRecentTurns": 3,
    "overviewBudget": 3000
  },
  "captureAssistantTurns": true
}
```

**关键参数说明：**
- `scoreThreshold`: 语义召回阈值（0-1），越低召回越多
- `recallTokenBudget`: 每次召回的 token 预算
- `commitTokenThreshold`: 超过此值自动归档历史
- `takeover.keepRecentTurns`: Context takeover 保留的最近轮数

---

## 使用方式

### 开发工作流

```bash
# 1. 启动 pi（笔记本）
pi

# 2. 长对话调试
你：帮我分析 GPD 的参数配置
pi：[基于历史记忆回答]

你：修改 config/gpd_params.yaml 的 threshold 为 0.6
pi：[修改文件]

# ... 100+ 轮对话 ...

# 3. 查看 OpenViking 状态
/viking status

# 4. 提交代码
你：git add . && git commit -m "调整 GPD 参数"
pi：[执行]

# 5. 推送到机械臂
git push origin main
```

### 续跑会话

```bash
# 继续昨天的对话
pi -c

你：昨天调到哪了？
pi：昨天把 GPD threshold 改成了 0.6，测试了 10 次...

你：好，现在继续调轨迹规划
# 直接继续，无需重复说明背景
```

### 代码检索

```bash
你：camera_info.yaml 在哪些文件里用到了？
pi：[通过 viking_search 检索]
    在以下文件中引用：
    1. src/peripherals/camera_node.py: 第 42 行
    2. launch/vision_pipeline.launch.py: 第 18 行
    ...
```

### 机械臂验证（无需 agent）

```bash
# SSH 到机械臂
ssh pi@192.168.31.98

# 拉取最新代码
cd ~/机械臂项目
git pull

# 编译
cd ros2_ws
colcon build

# 运行测试
source install/setup.bash
ros2 launch arm_control full_pipeline.launch.py

# 观察结果，发现问题后回到笔记本继续用 agent 调试
```

---

## pi Agent 内置工具

OpenViking 扩展为 pi 提供的原生工具：

### `viking_search`
语义搜索记忆和资源

```typescript
viking_search({
  query: "Docker X11 显示配置",
  limit: 5
})
```

### `viking_read`
读取 viking:// URI 内容

```typescript
viking_read({
  uri: "viking://resource/技术笔记/linux/Docker相关.md"
})
```

### `viking_remember`
显式保存重要信息

```typescript
viking_remember({
  content: "相机标定参数：fx=615.2, fy=615.3",
  tags: ["相机", "标定"]
})
```

### `viking_forget`
删除过时记忆

```typescript
viking_forget({
  query: "旧的 GPD 配置"
})
```

### `viking_browse`
浏览记忆树结构

```typescript
viking_browse({
  path: "viking://memory/"
})
```

---

## 验证效果

### 测试 1：长对话记忆

```bash
# Day 1
pi
你：调试 ROS2 节点通信问题
# ... 120 轮对话 ...
你：/viking status
# 查看已归档的轮次

# Day 2
pi -c
你：昨天解决到哪了？
pi：[准确回答昨天的进展]
```

**预期效果：**
- ✓ 跨会话记住历史
- ✓ 上下文不溢出
- ✓ 节省重复说明

### 测试 2：代码检索

```bash
你：找出所有用到 camera_info 的地方
pi：[调用 viking_search]
```

**预期效果：**
- ✓ 跨文件检索
- ✓ 语义理解（不只是关键词匹配）
- ✓ 比 grep 更智能

### 测试 3：失败经验记忆

```bash
# 第一次尝试
你：试试用 cv_bridge 转换图像
pi：尝试... 报错

# 50 轮后
你：还是要解决 cv_bridge
pi：之前尝试过，遇到 CMake 问题，建议...
```

**预期效果：**
- ✓ 记住失败经验
- ✓ 避免重复踩坑

---

## 故障排查

### 问题：状态栏显示 `OV ✗`

**排查：**
```bash
# 1. 检查 server 是否运行
curl http://localhost:1933/health

# 2. 查看 server 日志
tail -f ~/openviking.log

# 3. 检查端口占用
netstat -tlnp | grep 1933

# 4. 重启 server
pkill -f openviking-server
openviking-server
```

### 问题：召回为空

**排查：**
```bash
# 1. 确认已导入资源
ovcli resource list

# 2. 测试搜索
ovcli search "测试查询" --limit 3

# 3. 检查 scoreThreshold
# 编辑 ~/.pi/agent/extensions/openviking/config.json
# 尝试降低 scoreThreshold（如 0.3 → 0.2）

# 4. 查看详细日志
export OV_DEBUG_LOG=/tmp/ov-pi.log
pi
```

### 问题：报错 401/403

**排查：**
```bash
# 检查凭据配置
cat ~/.openviking/ovcli.conf

# 如果用 trusted-mode，需要配置：
[default]
endpoint = http://localhost:1933
account = your_account
user = your_user
api_key = your_key
```

### 问题：向量模型下载慢

**方案：**
```bash
# 方案 1：切换到国内镜像
export HF_ENDPOINT=https://hf-mirror.com
openviking-server init

# 方案 2：使用云端 API
openviking-server init
# 选择 Provider: openai
# Model: text-embedding-3-small
```

---

## 性能优化

### 减少召回延迟

```json
// config.json
{
  "recallTokenBudget": 1000,  // 降低预算
  "scoreThreshold": 0.4        // 提高阈值
}
```

### 减少归档频率

```json
{
  "commitTokenThreshold": 40000,  // 提高阈值
  "takeover": {
    "tokenThreshold": 50000       // 提高阈值
  }
}
```

### 使用更快的向量模型

```ini
# ov.conf
[embedding]
provider = sentence-transformers
model = paraphrase-MiniLM-L3-v2  # 更小更快（60MB）
```

---

## 维护建议

### 定期清理

```bash
# 查看存储占用
du -sh ~/.openviking/

# 清理旧会话（保留最近 30 天）
ovcli session clean --before 30d

# 重建向量索引（如果索引损坏）
ovcli resource reindex
```

### 备份记忆

```bash
# 导出会话
ovcli session export --output ~/backup/sessions.json

# 导出资源
tar -czf ~/backup/openviking-$(date +%Y%m%d).tar.gz ~/.openviking/
```

### 更新版本

```bash
# 更新 OpenViking
pip install openviking --upgrade
openviking-server doctor

# 更新 pi agent
npm update -g @earendil-works/pi-coding-agent

# 更新扩展（重新运行安装器）
bash <(curl -fsSL ...) --harness pi
```

---

## 参考资料

- [OpenViking 官方文档](https://docs.openviking.ai/zh/)
- [pi Agent GitHub](https://github.com/earendil-works/pi)
- [OpenViking GitHub](https://github.com/volcengine/OpenViking)
- [pi 扩展源码](https://github.com/volcengine/OpenViking/tree/main/examples/pi-coding-agent-extension)

---

## 总结

### 为什么这个架构最优

✅ **笔记本独享 OpenViking**
- 长对话记忆（100+ 轮不丢失）
- 跨会话续跑（节省重复劳动）
- 智能代码检索（语义理解）

✅ **机械臂保持纯净**
- 不占用额外资源
- 专注执行验证任务
- 简单可靠

✅ **清晰的工作流**
- 笔记本：思考 + 编码 + 调试
- Git：同步代码
- 机械臂：执行 + 验证 + 反馈

### 适用场景

这个方案特别适合：
- 长期迭代的项目（机械臂、视觉、控制系统）
- 需要频繁调试的复杂代码库
- 有明确的开发/生产环境分离
- 希望边缘设备保持轻量级

### 不适用场景

如果你的项目：
- 对话都很短（< 20 轮）
- 每次从头开始，不需要历史记忆
- 代码库很小（< 10 个文件）
- 更喜欢手动 grep/find

那么可能不需要 OpenViking，直接用原生 pi 即可。
