# OpenViking 使用指南

## ✅ 是的，必须启动后端

**OpenViking Server 是必需的**，原因：
1. **存储向量数据库** - 所有记忆和资源的 embedding 存储
2. **提供 API 服务** - pi Agent 扩展通过 HTTP 调用
3. **执行语义搜索** - 计算相似度、召回相关内容
4. **管理会话状态** - 跟踪对话、自动归档

**好消息**: 后端已经在运行了！

```bash
# 查看状态
curl http://localhost:1933/health
# 输出: {"status":"ok","healthy":true,"version":"0.4.16"}
```

---

## 🎯 使用方式

### 方式 1: 在 pi Agent 中自动使用（推荐）

**完全自动，无需手动操作！**

```bash
# 启动 pi
pi

# 或续跑上次会话
pi -c
```

**如何知道已连接？**
- 底部状态栏显示：`OV ✓ session:abc123 synced:0 pending:0`
- 如果显示 `OV ✗` 说明连接失败

**自动功能：**
1. **长对话记忆** - 超过 20K tokens 自动归档，可以无限对话
2. **智能召回** - Agent 自动从历史中召回相关内容
3. **代码检索** - 问 "XXX 在哪个文件？" Agent 会自动搜索
4. **失败经验** - 自动记住尝试过的方案

**示例对话：**

```
你：帮我调试 GPD 参数
pi：[开始调试...]

# ... 50 轮对话后 ...

你：今天先到这，明天继续
pi：好的

# 第二天
pi -c

你：昨天调到哪了？
pi：昨天我们调整了 GPD 的 threshold 参数，从 0.5 改到 0.6，
    测试了 10 次，成功率从 60% 提升到 75%...
    [自动从归档记忆中召回]
```

### 方式 2: 在 pi 中手动查询

```bash
pi

# 在 pi 中执行命令
/viking status       # 查看 OpenViking 状态
/viking search 相机  # 手动搜索记忆
```

### 方式 3: 通过 Python API（高级）

```python
import requests

# 搜索记忆
response = requests.post(
    'http://localhost:1933/api/v1/search',
    json={
        'query': '机械臂抓取',
        'limit': 5
    }
)
results = response.json()
```

---

## 📦 导入项目资源（可选但推荐）

虽然 pi 会自动使用 OpenViking，但**手动导入项目资源可以让检索更强大**：

```bash
# 由于 ovcli 不可用，使用 Python 脚本导入
python3 << 'EOF'
import requests
import os

def add_resource(path, name, type_="code"):
    """导入资源到 OpenViking"""
    url = "http://localhost:1933/api/v1/resources"
    
    # 读取文件内容
    if os.path.isfile(path):
        with open(path, 'r') as f:
            content = f.read()
        
        response = requests.post(url, json={
            "path": path,
            "name": name,
            "type": type_,
            "content": content
        })
        print(f"✓ 已导入: {name}")
    else:
        print(f"✗ 文件不存在: {path}")

# 导入示例
add_resource("/ws/README.md", "项目README", "document")
add_resource("/ws/PROJECT_STRUCTURE.md", "项目结构", "document")
EOF
```

**注意**: 上面只是示例。由于缺少 ovcli，资源导入功能受限，但**不影响核心的长对话记忆功能**。

---

## 🧪 测试验证

### 测试 1: Server 是否运行
```bash
curl http://localhost:1933/health
# 预期: {"status":"ok","healthy":true}
```

### 测试 2: pi 是否连接
```bash
pi
# 看底部状态栏是否显示 "OV ✓"
# 输入 /viking status 查看详细状态
# 输入 exit 退出
```

### 测试 3: 长对话记忆
```bash
pi
# 进行长对话（20+ 轮）
你：我们来测试长对话记忆
pi：好的，我们开始
你：第一个问题...
# ... 继续对话 ...
# 观察是否会自动归档（日志中会显示）

# 第二天
pi -c
你：昨天我们聊了什么？
pi：[应该能回忆起来]
```

---

## 🔧 常见问题

### Q1: 必须导入资源吗？
**不必须！** 核心的长对话记忆功能不需要导入资源。导入资源只是增强代码检索能力。

### Q2: Server 崩溃了怎么办？
```bash
# 重启
pkill -f openviking-server
nohup openviking-server > ~/openviking.log 2>&1 &
sleep 10
curl http://localhost:1933/health
```

### Q3: pi 显示 OV ✗ 怎么办？
```bash
# 1. 检查 server
curl http://localhost:1933/health

# 2. 检查配置
cat ~/.openviking/ovcli.conf
# 应该显示: {"url": "http://127.0.0.1:1933"}

# 3. 重启 pi
```

### Q4: 如何关闭 OpenViking？
```bash
# 如果不想用了，直接杀掉 server
pkill -f openviking-server

# pi 会自动检测并禁用扩展（显示 OV ✗）
```

### Q5: 占用资源多吗？
```bash
# 查看资源占用
ps aux | grep openviking-server
# 约占用 300-500MB 内存

du -sh ~/.openviking/data
# 数据占用根据使用情况增长
```

---

## 💡 最佳实践

### 1. 每日工作流
```bash
# 早上
pi -c  # 续跑昨天的会话
你：昨天的进展总结一下

# 工作中
# 正常对话，OpenViking 在后台自动工作

# 晚上
你：今天完成的工作记录一下
# OpenViking 会自动保存到长期记忆
```

### 2. 调试会话
```bash
pi
你：机械臂抓取失败率 40%，帮我分析原因

# OpenViking 会自动：
# 1. 搜索历史中类似问题
# 2. 召回之前的解决方案
# 3. 记住本次调试过程
# 4. 避免重复尝试失败的方案
```

### 3. 定期清理
```bash
# 每月清理一次（保持性能）
# 目前没有 ovcli，可以手动删除旧数据
find ~/.openviking/data -mtime +30 -type f -delete
```

---

## 🎓 核心概念

### 工作原理
```
你的问题
    ↓
pi Agent 接收
    ↓
OpenViking 扩展自动工作：
  1. 搜索历史记忆（语义相似度）
  2. 将相关内容注入上下文
  3. 记录本次对话
  4. 超过阈值自动归档
    ↓
pi Agent 回答（带历史上下文）
```

### 关键配置
`~/.pi/agent/extensions/openviking/config.json`:
- `commitTokenThreshold: 20000` - 超过 20K tokens 自动归档
- `scoreThreshold: 0.35` - 召回阈值（越低召回越多）
- `recallTokenBudget: 2000` - 每次召回的 token 预算

---

## 📊 监控

```bash
# 实时查看日志
tail -f ~/openviking_final.log

# 查看 server 状态
ps aux | grep openviking-server

# 查看数据大小
du -sh ~/.openviking/data

# 查看 pi 会话
ls -lh ~/.pi/agent/sessions/
```

---

## 总结

✅ **必须启动后端** - 已经在运行了  
✅ **自动使用** - 启动 pi 就会自动连接  
✅ **无需手动操作** - OpenViking 在后台自动工作  
✅ **主要价值** - 长对话记忆，让 agent 能"记住"项目历史

**现在就可以开始使用了**: `pi` 或 `pi -c`
