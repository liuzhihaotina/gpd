

# 统一多模态语音助手规划（后续阶段）

## 目标

当前 `vllm_track.launch.py` 是专用目标追踪程序。它把所有语音问题送入“目标检测 + 坐标输出”Prompt，只要模型返回四个坐标，就直接启动追踪。因此：

```text
“桌面上有什么东西”
    -> 被误当成目标检测请求
    -> 返回 xyxy
    -> 播报开始追踪
```

目标改为统一语音助手：

```text
语音唤醒
  -> Workspace ASR
  -> 意图路由
      ├── track       目标跟踪
      ├── scene       摄像头场景问答
      ├── chat        普通对话
      └── web_search  联网搜索后回答
  -> SiliconFlow/阿里云模型处理
  -> Workspace TTS
```

## 现状分析

### 追踪模式

启动：

```bash
ros2 launch large_models vllm_track.launch.py mode:=1
```

代码：

```text
large_models/vllm_track.py
```

当前行为：

- Prompt 强制模型识别目标和坐标。
- 只解析 `xyxy`。
- `xyxy` 长度为 4 时直接 `start_track=True`。
- 播放 `start_track_audio_path`。
- 没有通用问答分支。
- 没有“用户是否明确要求追踪”的判断。

### 视觉问答模式

启动：

```bash
ros2 launch large_models vllm_with_camera.launch.py
```

代码：

```text
large_models/vllm_with_camera.py
```

当前行为：

- 接收语音和摄像头图像。
- 把模型返回内容发布到 TTS。
- 不启动追踪。
- 当前 `PROMPT` 为空，需要补充通用视觉问答 Prompt。

### 语音和 TTS

保留现有接口：

```text
vocal_detect/asr_result
agent_process/result
tts_node/tts_text
tts_node/play_finish
```

ASR/TTS 后端继续使用已完成的 Workspace Chat HTTP/SSE 适配层。

## 统一输出协议

模型必须输出单个 JSON 对象，不允许额外 Markdown、解释或思维过程：

```json
{
  "intent": "scene|track|chat|web_search",
  "query": "用户原始问题",
  "reply": "直接回复内容，可为空",
  "object": "目标名称，可为空",
  "xyxy": []
}
```

### scene：场景问答

用户：

```text
桌面上有什么东西
你看到了什么
```

输出：

```json
{
  "intent": "scene",
  "query": "桌面上有什么东西",
  "reply": "桌面上有一个红色方块、一个蓝色杯子。",
  "object": "",
  "xyxy": []
}
```

行为：

- 不移动机械臂。
- 不启动追踪。
- 直接 TTS 播报 `reply`。

### track：目标跟踪

用户必须明确表达跟踪意图，例如：

```text
追踪红色方块
跟着紫色球移动
跟踪桌面上的杯子
```

输出：

```json
{
  "intent": "track",
  "query": "追踪红色方块",
  "reply": "开始追踪红色方块。",
  "object": "red block",
  "xyxy": [100, 120, 260, 300]
}
```

行为：

- 坐标合法时启动追踪。
- 播报 `reply` 或本地开始追踪音。
- 坐标无效时不启动追踪，播报重新描述提示。
- 不允许 `scene`、`chat`、`web_search` 分支启动机械臂。

### chat：普通对话

用户：

```text
你是谁
你能做什么
```

输出：

```json
{
  "intent": "chat",
  "query": "你是谁",
  "reply": "我是机械臂视觉助手。",
  "object": "",
  "xyxy": []
}
```

行为：

- 不调用摄像头追踪。
- 直接 TTS 播报。

### web_search：联网搜索

用户：

```text
今天北京天气怎么样
帮我查一下最新的人工智能新闻
```

输出：

```json
{
  "intent": "web_search",
  "query": "今天北京天气怎么样",
  "reply": "",
  "object": "",
  "xyxy": []
}
```

行为：

1. 程序调用搜索服务。
2. 限制结果数量和文本长度。
3. 将搜索结果交给 LLM 总结。
4. TTS 播报摘要。
5. 禁止模型直接执行任意 URL、命令或机械臂动作。

## 路由设计

新增统一节点：

```text
large_models/unified_assistant.py
```

建议节点职责：

1. 订阅：

```text
vocal_detect/asr_result
```

2. 获取最新相机图像。
3. 调用意图模型。
4. 严格解析 JSON。
5. 按 `intent` 路由。
6. 发布 TTS 文本。
7. 仅 `track` 分支调用追踪器。
8. 播报结束后重新启用唤醒。

建议复用：

```text
AgentProcess
ObjectTracker
WorkspaceAudioClient
speech.play_audio
```

不建议继续让 `vllm_track.py` 处理全部语音意图。

## 模型分工

### SiliconFlow

当前视觉模型：

```text
Qwen/Qwen3-VL-32B-Instruct
```

适合：

- 图片场景描述。
- 目标识别。
- 空间关系理解。
- 目标框提取。

### 阿里云 Workspace

可继续使用业务空间模型：

```text
qwen3.8-omni-flash
qwen3.5-omni-plus
```

建议：

- ASR：`qwen3.8-omni-flash`。
- TTS：`qwen3.5-omni-plus`。
- 视觉和意图：先沿用 SiliconFlow，避免同时切换多个变量。

## Prompt 设计

统一 Prompt 必须明确禁止误触发追踪：

```text
你是 ArmPi Ultra 机械臂语音助手。

根据用户语音、当前图像和对话上下文选择意图：
- track：用户明确要求追踪、跟踪、跟随目标时使用。
- scene：用户询问画面、桌面、看到什么、有哪些物体时使用。
- chat：普通对话和能力询问时使用。
- web_search：用户明确要求最新信息、天气、新闻或查询网络资料时使用。

“桌面上有什么东西”必须返回 scene，不能返回 track。
只有明确的追踪请求才能返回 track。

只输出 JSON：
{
  "intent": "scene|track|chat|web_search",
  "query": "用户原话",
  "reply": "中文简短回复，web_search 可为空",
  "object": "track 目标名称，否则为空",
  "xyxy": [xmin, ymin, xmax, ymax]
}
```

## 代码校验规则

### JSON

- 禁止直接 `json.loads` 后无校验使用。
- 去除 ```json 包裹。
- 顶层必须是对象。
- `intent` 必须属于白名单。
- `xyxy` 必须是 4 个数字。
- 坐标必须在图像范围内。
- 失败时走 TTS 错误回复，不启动动作。

### 追踪

只有以下条件全部满足才启动：

```python
intent == 'track'
用户原话含明确跟踪语义，或模型 intent 可信
xyxy 长度 == 4
坐标范围合法
当前未在执行其他动作
```

### 非追踪

以下 intent 永远不启动机械臂追踪：

```python
scene
chat
web_search
```

## 搜索服务规划

联网搜索不是当前 LLM/VLM 自动具备的能力，需要外部搜索 API。

候选：

```text
Tavily
Bing Web Search
SerpAPI
Google Custom Search
自建搜索代理
```

新增接口：

```python
class SearchClient:
    def search(self, query: str, max_results: int = 5) -> list:
        ...
```

安全限制：

- API Key 使用环境变量。
- 请求超时 10 秒。
- 最多 5 条结果。
- 每条结果限制长度。
- 不执行网页返回的命令。
- 不把搜索结果直接作为机械臂控制指令。
- 搜索失败时播报“暂时无法联网查询”。

第一阶段可以先不接搜索，只返回：

```text
联网搜索功能尚未配置。
```

## 启动方式规划

### 兼容旧模式

保留：

```bash
ros2 launch large_models vllm_track.launch.py
```

用途：专用追踪调试。

保留：

```bash
ros2 launch large_models vllm_with_camera.launch.py
```

用途：专用视觉问答调试。

### 新统一模式

新增：

```text
large_models/unified_assistant.launch.py
```

启动：

```bash
ros2 launch large_models unified_assistant.launch.py mode:=1
```

统一模式启动：

```text
相机
机械臂底层
vocal_detect
agent_process 或 unified_assistant
tts_node
```

不能同时启动：

```text
vllm_track
vllm_with_camera
unified_assistant
```

否则会产生重复订阅、重复 TTS、重复唤醒服务和同名 ROS 节点。

## 实施阶段

### 阶段 A：修复视觉问答

1. 给 `vllm_with_camera.py` 添加通用视觉 Prompt。
2. 启动 `vllm_with_camera.launch.py`。
3. 验证“桌面上有什么东西”只播报，不追踪。
4. 验证 `play_finish` 后唤醒恢复。

### 阶段 B：修复追踪误触发

1. 修改 `vllm_track.py` Prompt，增加 `intent`。
2. 只接受 `intent=track`。
3. `scene/chat/web_search` 只发布 TTS。
4. 保留坐标合法性检查。
5. 添加模型原始 JSON 日志，但隐藏 API Key。

### 阶段 C：统一助手

1. 新增 `unified_assistant.py`。
2. 新增统一 Launch 文件。
3. 迁移意图解析和路由。
4. 复用追踪器和 TTS。
5. 验证单节点、单服务、单串口。

### 阶段 D：联网搜索

1. 选择搜索服务。
2. 添加 `SearchClient`。
3. 配置环境变量。
4. 增加超时和结果截断。
5. 验证天气、新闻、普通问题。
6. 验证搜索结果不会触发动作。

## 测试矩阵

| 语音 | 期望意图 | 期望行为 |
|---|---|---|
| 桌面上有什么东西 | scene | 描述桌面，不追踪 |
| 你看到了什么 | scene | 描述画面，不追踪 |
| 追踪红色方块 | track | 启动追踪 |
| 跟着紫色球移动 | track | 启动追踪 |
| 你是谁 | chat | 语音回复 |
| 你能做什么 | chat | 语音回复 |
| 查一下今天北京天气 | web_search | 搜索后回复 |
| 搜索最新 AI 新闻 | web_search | 搜索后回复 |
| 模糊目标描述 | scene 或 chat | 不启动动作 |
| 模型返回坏 JSON | error | 播报错误，不动作 |
| xyxy 为空 | error | 播报未找到目标，不动作 |

## 安全验收

- “桌面上有什么”绝不启动追踪。
- 普通聊天绝不移动机械臂。
- 搜索结果绝不直接触发动作。
- 坏 JSON 不导致线程崩溃。
- 重复启动自动清理旧 ROS 节点。
- 语音设备与机械臂串口不冲突。
- TTS 失败后仍发送 `play_finish`。
- API Key 不进入日志。

## 规划完成标准

- 统一助手能区分 scene、track、chat、web_search。
- 桌面描述只播报，不追踪。
- 明确追踪请求才启动追踪。
- 普通对话有语音回答。
- 搜索接口可插拔。
- 旧专用模式仍可单独调试。
- 连续 10 轮混合请求无死锁、无重复节点、无误动作。
