# OpenViking 部署完成总结

## 部署状态 ✅

**部署时间**: 2026-08-23 12:22  
**部署位置**: Docker 容器 (Ubuntu)  
**部署用途**: 为 pi Agent 提供长对话记忆和代码检索能力

---

## 已部署组件

### 1. OpenViking Server ✅
- **版本**: 0.4.16
- **运行状态**: 正常运行 (PID 3594746)
- **监听地址**: http://127.0.0.1:1933
- **健康检查**: `{"status":"ok","healthy":true}`
- **认证模式**: dev (无需认证)
- **日志文件**: `~/openviking_final.log`

### 2. Embedding 配置 ✅
- **Provider**: OpenAI (兼容)
- **API**: 硅基流动 (https://api.siliconflow.cn/v1)
- **模型**: BAAI/bge-large-zh-v1.5
- **维度**: 1024
- **API Key**: sk-crydypdzcxrsabivbleevvvgxkbgqtidyphvwtnsbmveebzq

### 3. VLM 配置 ✅
- **Provider**: OpenAI (兼容)
- **API**: DeepSeek (https://api.deepseek.com/v1)
- **模型**: deepseek-chat
- **API Key**: sk-e3091701461c429ba415687268dc9e06

### 4. pi Agent 集成 ✅
- **版本**: 0.84.2
- **扩展位置**: `~/.pi/agent/extensions/openviking`
- **配置**: 已在 `settings.json` 中注册
- **凭据**: `/root/.openviking/ovcli.conf`

---

## 配置文件位置

```
/root/.openviking/
├── ov.conf           # OpenViking Server 配置
├── ovcli.conf        # CLI 凭据
└── data/             # 数据存储目录

/root/.pi/agent/
├── settings.json     # pi Agent 配置
└── extensions/
    └── openviking/   # 扩展代码
```

---

## 使用方法

### 1. 启动 pi Agent
```bash
pi
# 或续跑昨天的会话
pi -c
```

启动后，底部状态栏应显示：`OV ✓ session:xxxxx ...`

### 2. 查看 OpenViking 状态
在 pi 中执行：
```
/viking status
```

### 3. 手动搜索记忆
```bash
ovcli search "查询内容" --limit 5
```

### 4. 导入项目资源（推荐）
```bash
# 导入核心代码
ovcli resource add /ws/src --name "GPD核心代码" --type code

# 导入项目文档
ovcli resource add /ws/docs --name "项目文档" --type document

# 导入配置
ovcli resource add /ws/cfg --name "配置文件" --type config

# 查看已导入资源
ovcli resource list
```

---

## 核心功能

### 长对话记忆
- **自动归档**: 超过 20K tokens 自动归档历史
- **智能召回**: 基于语义搜索相关历史
- **跨会话**: `pi -c` 续跑昨天的对话

### 代码检索
- **语义搜索**: 比 grep 更智能
- **跨文件**: 全项目检索
- **上下文理解**: 理解代码意图

### 失败经验库
- **自动记录**: 调试失败自动保存
- **避免重复**: 记住已尝试的方案
- **轨迹追溯**: 回顾解决历程

---

## 维护命令

### 查看 Server 状态
```bash
curl http://localhost:1933/health
```

### 重启 Server
```bash
pkill -f openviking-server
openviking-server > ~/openviking.log 2>&1 &
```

### 查看日志
```bash
tail -f ~/openviking_final.log
```

### 清理旧数据
```bash
# 清理 30 天前的会话
ovcli session clean --before 30d

# 查看存储占用
du -sh ~/.openviking/data
```

---

## 配置优化（可选）

编辑 `~/.pi/agent/extensions/openviking/config.json`:

```json
{
  "scoreThreshold": 0.35,           // 检索阈值 (越低召回越多)
  "recallTokenBudget": 2000,        // 每次召回的 token 预算
  "commitTokenThreshold": 20000,    // 自动归档阈值
  "takeover": {
    "enabled": true,
    "tokenThreshold": 30000,        // Context takeover 阈值
    "keepRecentTurns": 3            // 保留最近几轮完整对话
  }
}
```

---

## 常见问题

### Q: 状态栏显示 `OV ✗`
```bash
# 检查 server 是否运行
curl http://localhost:1933/health

# 重启 server
pkill -f openviking-server
openviking-server > ~/openviking.log 2>&1 &
```

### Q: 召回结果为空
```bash
# 确认已导入资源
ovcli resource list

# 降低阈值
# 编辑 ~/.pi/agent/extensions/openviking/config.json
# 将 scoreThreshold 从 0.35 改为 0.25
```

### Q: Server 端口被占用
```bash
# 查找占用进程
python3 << 'EOF'
import os
for line in open('/proc/net/tcp'):
    if ':078D' in line and ' 0A ' in line:
        inode = line.split()[9]
        for pid in os.listdir('/proc'):
            if pid.isdigit():
                try:
                    for fd in os.listdir(f'/proc/{pid}/fd'):
                        if f'socket:[{inode}]' in os.readlink(f'/proc/{pid}/fd/{fd}'):
                            print(f"PID {pid}: {open(f'/proc/{pid}/cmdline').read()}")
                except: pass
EOF

# 杀掉占用进程
kill -9 <PID>
```

---

## 下一步建议

1. **导入项目资源** - 让 agent 能检索代码和文档
2. **测试长对话** - 运行 100+ 轮对话测试自动归档
3. **配置标签** - 为不同问题类型设置标签便于检索
4. **定期清理** - 每周清理过时记忆

---

## 注意事项

⚠️ **机械臂端无需部署** - OpenViking 完全在笔记本端运行  
⚠️ **首次索引较慢** - 导入大量代码时首次索引需要几分钟  
⚠️ **资源占用** - Server 约占用 1.5GB 内存  
⚠️ **API 费用** - embedding 和 VLM 都使用云端 API，会产生费用

---

## 技术支持

- OpenViking 文档: https://docs.openviking.ai/zh/
- pi Agent GitHub: https://github.com/earendil-works/pi
- 本地日志: `~/openviking_final.log`
- 配置文件: `/root/.openviking/ov.conf`
