# OpenViking + pi Agent 使用技巧与最佳实践

## 长对话管理

### 技巧 1：利用 Context Takeover

**问题：** 对话超过 100 轮后，上下文窗口爆满

**方案：** 让 OpenViking 自动管理

```bash
# 配置自动归档阈值
# ~/.pi/agent/extensions/openviking/config.json
{
  "commitTokenThreshold": 20000,  # 超过 20k token 自动归档
  "takeover": {
    "enabled": true,
    "tokenThreshold": 30000,      # 超过 30k 开始接管上下文
    "keepRecentTurns": 3          # 保留最近 3 轮完整对话
  }
}
```

**效果：**
- 第 1-50 轮：正常对话
- 第 51 轮：自动归档前 30 轮，保留概要
- 第 100 轮：再次归档，总是保持最近 3 轮 + 历史概要
- 第 200 轮：仍能记住第 10 轮的讨论内容

---

### 技巧 2：手动标记重要节点

**场景：** 调试完一个大问题，想明确记录

```bash
你：记住：相机标定参数已确定为 fx=615.2, fy=615.3，畸变系数 k1=-0.15
pi：[自动调用 viking_remember 保存]

# 或明确要求
你：用 viking_remember 保存刚才的解决方案
pi：[保存到长期记忆]
```

**好处：** 下次对话直接召回关键结论，不需要重新推导

---

### 技巧 3：会话续跑策略

```bash
# 短暂中断（< 1 小时）
pi -c  # 直接续跑

# 跨天继续
pi -c
你：昨天调到哪了？总结一下
pi：[基于归档 overview 总结]

# 全新开始但需要历史
pi  # 新会话
你：搜索一下我之前怎么解决 Docker X11 问题的
pi：[调用 viking_search 召回]
```

---

## 代码检索优化

### 技巧 4：精准检索

**低效方式：**
```bash
你：camera_info 在哪里？
pi：[可能返回几十个结果]
```

**高效方式：**
```bash
你：ROS2 中 camera_info.yaml 被哪些节点加载？
pi：[语义理解，精准召回]

你：GPD 抓取检测的主循环在哪个文件？
pi：[定位到具体实现]
```

**原则：** 提供上下文关键词（技术栈、功能模块）

---

### 技巧 5：项目结构分层导入

**不推荐：** 一次性导入整个仓库

```bash
# ❌ 太宽泛
ovcli resource add ~/机械臂项目
```

**推荐：** 按模块分层导入

```bash
# ✅ 分模块
ovcli resource add ~/机械臂项目/ros2_ws/src/peripherals \
  --name "外设驱动" --type code

ovcli resource add ~/机械臂项目/ros2_ws/src/gpd \
  --name "抓取检测" --type code

ovcli resource add ~/机械臂项目/docs \
  --name "项目文档" --type document

ovcli resource add ~/机械臂项目/config \
  --name "配置文件" --type config
```

**好处：**
- 检索更精准
- 更新更方便
- 可以针对性调整检索参数

---

### 技巧 6：排除无用文件

```bash
# 创建 .ovignore 文件（类似 .gitignore）
cat > ~/机械臂项目/.ovignore << EOF
*.pyc
__pycache__/
build/
install/
log/
*.bag
*.so
*.o
node_modules/
.venv/
EOF

# 导入时自动排除
ovcli resource add ~/机械臂项目 --respect-ignore
```

---

## 记忆管理

### 技巧 7：定期清理过时记忆

**问题：** 旧的错误信息干扰当前判断

```bash
# 场景：之前用 OpenCV 3.x，现在升级到 4.x
你：用 viking_forget 删除所有关于 OpenCV 3.x 的记忆
pi：[搜索并删除相关记忆]

# 或通过 CLI
ovcli memory search "OpenCV 3" --delete
```

---

### 技巧 8：标签化管理

```bash
你：记住这个方案，标签：相机标定、最终版本
pi：viking_remember({
  content: "...",
  tags: ["相机标定", "最终版本"]
})

# 检索时指定标签
你：搜索标签为"最终版本"的记忆
pi：viking_search({
  query: "",
  tags: ["最终版本"]
})
```

---

### 技巧 9：分会话管理

**场景：** 同时进行多个独立任务

```bash
# 任务 A：调试视觉模块
pi --session vision-debug

# 任务 B：优化轨迹规划
pi --session motion-planning

# 任务 C：修复通信问题
pi --session ros-comms

# 好处：记忆互不干扰，但都能跨会话召回
```

---

## 调试与排查

### 技巧 10：启用调试日志

```bash
# 临时启用
export OV_DEBUG_LOG=/tmp/ov-pi.log
pi

# 实时查看
tail -f /tmp/ov-pi.log

# 查看召回详情
grep "recall" /tmp/ov-pi.log | tail -20
```

---

### 技巧 11：查看 OpenViking 状态

```bash
# 在 pi 中
/viking status

# 输出示例：
# Session: abc123-def456
# Synced turns: 45
# Pending turns: 2
# Last commit: 2026-08-15 14:32:10
# Takeover: enabled (28k/30k tokens)
```

---

### 技巧 12：手动触发归档

```bash
# 场景：完成了一个大功能，想立即归档
你：/viking commit
pi：[强制 commit，生成 archive overview]

# 好处：
# 1. 释放上下文空间
# 2. 立即生成可检索的历史概要
# 3. 防止意外中断导致丢失
```

---

## 提示词优化

### 技巧 13：利用历史上下文

**低效：**
```bash
你：修改 GPD 参数
pi：哪个参数？在哪个文件？
你：threshold，在 config/gpd_params.yaml
pi：改成多少？
你：0.6
```

**高效：**
```bash
你：把 config/gpd_params.yaml 里的 threshold 改成 0.6，
    之前测试过 0.5 效果不好，0.6 在昨天的验证中成功率最高
pi：[理解完整上下文，直接修改]
```

**原则：** 一次性提供完整信息，减少来回确认

---

### 技巧 14：明确参考历史

```bash
你：继续用昨天调 GPD 时的方法来调相机曝光参数
pi：[召回相关记忆，应用同样的调试策略]

你：这个问题和上周的 ROS2 通信问题类似，看看当时怎么解决的
pi：[viking_search 检索历史方案]
```

---

### 技巧 15：区分探索和执行

**探索阶段：**
```bash
你：分析一下为什么抓取成功率低，可能的原因有哪些？
pi：[只分析，不修改代码]
```

**执行阶段：**
```bash
你：就按方案 2 改，修改 GPD threshold 和 grasp_filter 参数
pi：[明确指令，直接执行]
```

---

## 资源管理

### 技巧 16：增量更新资源

```bash
# 代码更新后，重新索引
ovcli resource update 机械臂代码

# 或自动监控变化（如果支持）
ovcli resource watch ~/机械臂项目/ros2_ws/src
```

---

### 技巧 17：临时导入外部资料

```bash
# 场景：参考了一篇论文，想让 agent 也能检索
ovcli resource add ~/Downloads/GPD论文.pdf \
  --name "GPD论文" \
  --temporary \
  --ttl 7d  # 7 天后自动删除
```

---

### 技巧 18：导出和分享记忆

```bash
# 导出特定主题的记忆
ovcli session export \
  --query "机械臂调试" \
  --output ~/分享/机械臂调试经验.json

# 导入到另一台机器
ovcli session import ~/分享/机械臂调试经验.json
```

---

## 工作流最佳实践

### 实践 1：每日工作流

```bash
# 早上启动
pi -c  # 续跑昨天会话

你：昨天的进展总结
pi：[基于归档 overview 回顾]

你：今天计划：1. 修复 bug X，2. 优化性能 Y
# ... 工作 ...

# 晚上收尾
你：今天完成的工作记录一下
pi：[viking_remember 保存关键结论]

你：/viking commit
# 归档今天的对话

# 关闭
exit
```

---

### 实践 2：调试会话模板

```bash
# 1. 问题描述
你：机械臂抓取失败率 40%，现象是...

# 2. 检索历史
你：搜索一下之前类似问题的解决方案

# 3. 分析
你：分析可能原因，结合历史经验

# 4. 方案对比
你：列出 3 个可行方案，说明优缺点

# 5. 选择执行
你：就用方案 2，修改代码

# 6. 验证记录
你：验证结果：成功率提升到 80%，记录这个方案
```

---

### 实践 3：代码审查流程

```bash
# 生成代码后
你：审查刚才生成的代码，检查：
    1. 是否有潜在的空指针
    2. ROS2 生命周期管理是否正确
    3. 是否符合项目代码风格

pi：[自我审查，提出改进建议]

你：应用建议 1 和 3，建议 2 不必要

# 提交前
你：生成这次修改的 commit message
pi：[基于修改内容生成]

你：git add . && git commit -m "$(上面的 message)"
```

---

## 性能优化

### 优化 1：控制召回预算

```json
// 对话很少涉及历史
{
  "recallTokenBudget": 500,
  "scoreThreshold": 0.5
}

// 需要深度历史参考
{
  "recallTokenBudget": 3000,
  "scoreThreshold": 0.3
}
```

---

### 优化 2：分级资源重要性

```bash
# 核心代码：高权重，低阈值
ovcli resource add ~/src/core \
  --weight 1.5 \
  --score-threshold 0.3

# 测试代码：低权重，高阈值
ovcli resource add ~/tests \
  --weight 0.5 \
  --score-threshold 0.5
```

---

### 优化 3：向量模型选择

```bash
# 速度优先（适合频繁检索）
Provider: sentence-transformers
Model: paraphrase-MiniLM-L3-v2  # 60MB, 快

# 精度优先（适合复杂项目）
Provider: sentence-transformers
Model: bge-large-zh  # 1.3GB, 准

# 平衡选择
Provider: sentence-transformers
Model: bge-small-zh  # 200MB, 适中
```

---

## 协作与同步

### 技巧 19：团队共享知识库

```bash
# 1. 导出团队知识
ovcli resource export --output team-knowledge.tar.gz

# 2. 团队成员导入
ovcli resource import team-knowledge.tar.gz

# 3. 同步更新
# 定期重新导出/导入
```

---

### 技巧 20：跨设备同步配置

```bash
# 主机配置
~/.openviking/ov.conf
~/.pi/agent/extensions/openviking/config.json

# 同步到其他设备
scp ~/.openviking/ov.conf 另一台机器:~/.openviking/
scp -r ~/.pi 另一台机器:~/

# 或用 Git 管理配置
cd ~/.openviking
git init
git add ov.conf
git commit -m "初始配置"
git push
```

---

## 故障恢复

### 技巧 21：备份关键会话

```bash
# 重要调试会话
你：/viking export current-session.json
pi：[导出当前会话]

# 恢复
ovcli session import current-session.json
```

---

### 技巧 22：索引损坏修复

```bash
# 症状：检索无结果，或报错
ovcli resource reindex --all

# 重建特定资源
ovcli resource reindex 机械臂代码
```

---

### 技巧 23：清理僵尸会话

```bash
# 查看所有会话
ovcli session list

# 删除未完成的会话
ovcli session clean --status incomplete

# 删除 30 天前的会话
ovcli session clean --before 30d
```

---

## 进阶技巧

### 技巧 24：自定义技能（Skill）

```bash
# 定义常用操作为 Skill
cat > ~/.openviking/skills/build_ros.md << EOF
# 编译 ROS2 工作空间

\`\`\`bash
cd ~/机械臂项目/ros2_ws
colcon build --symlink-install
source install/setup.bash
\`\`\`
EOF

# 使用
你：执行 build_ros skill
pi：[自动执行编译流程]
```

---

### 技巧 25：条件召回

```bash
# 只在特定场景召回
你：@tag=性能优化 如何提升 GPD 速度？
pi：[只召回带"性能优化"标签的记忆]

你：@resource=项目文档 查看架构设计
pi：[只从文档资源检索]
```

---

### 技巧 26：多模态记忆（如果支持）

```bash
# 保存带图片的记忆
你：记住这个抓取姿态（附图片），标签：成功案例
pi：[保存图片 + 描述]

# 检索
你：找出所有成功抓取的案例图片
pi：[返回图片列表]
```

---

## 总结：黄金法则

### 记忆管理三原则

1. **及时标记**：完成重要工作立即用 `viking_remember` 保存
2. **定期清理**：每月清理一次过时记忆
3. **主动归档**：完成大功能后手动 `/viking commit`

### 检索优化三要素

1. **精确提问**：包含技术栈、模块名、功能描述
2. **分层导入**：按模块而非整个仓库导入资源
3. **调整阈值**：根据检索效果调整 `scoreThreshold`

### 工作流三步骤

1. **开始**：`pi -c` 续跑 + 回顾昨天进展
2. **过程**：长对话 + 定期 commit
3. **结束**：记录关键结论 + 归档会话

---

## 常见反模式（避免）

### ❌ 反模式 1：过度依赖召回

**问题：**
```bash
你：帮我改代码
pi：需要先看代码
你：自己用 viking_read 去看
```

**正确：**
```bash
你：修改 src/gpd/detector.py 的 filter_grasps 函数，
    增加角度过滤逻辑
pi：[直接操作]
```

**原则：** 你比 Agent 更清楚上下文，主动提供比让它检索更高效

---

### ❌ 反模式 2：频繁手动 commit

**问题：**
```bash
# 每 5 轮就 /viking commit
# 导致生成大量碎片化 archive
```

**正确：**
```bash
# 让自动 commit 机制工作
# 只在完成大功能时手动 commit
```

---

### ❌ 反模式 3：导入无关资源

**问题：**
```bash
ovcli resource add /  # 导入整个文件系统
```

**正确：**
```bash
# 只导入项目相关目录
ovcli resource add ~/机械臂项目
ovcli resource add ~/docs
```

---

## 参考检查清单

### 每周检查

- [ ] 清理过时记忆（`ovcli memory clean --before 7d`）
- [ ] 查看存储占用（`du -sh ~/.openviking`）
- [ ] 更新项目资源索引（`ovcli resource update --all`）
- [ ] 备份关键会话（`ovcli session export`）

### 每月检查

- [ ] 更新 OpenViking 版本（`pip install openviking --upgrade`）
- [ ] 重建向量索引（`ovcli resource reindex --all`）
- [ ] 检查 Server 日志大小（`du -sh ~/openviking.log`）
- [ ] 优化配置参数（根据使用情况调整）

### 问题排查清单

遇到问题时，依次检查：

1. [ ] Server 是否运行（`curl http://localhost:1933/health`）
2. [ ] 扩展是否加载（`pi list`）
3. [ ] 状态栏是否显示 `OV ✓`
4. [ ] 资源是否导入（`ovcli resource list`）
5. [ ] 检索是否正常（`ovcli search "测试"`）
6. [ ] 查看调试日志（`tail -f /tmp/ov-pi.log`）
