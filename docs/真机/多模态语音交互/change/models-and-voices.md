# ArmPi Ultra 多模态语音交互：模型与音色清单

更新时间：2026-10-07

## 1. 当前实际使用模型

| 链路 | 配置变量 | 当前值 | 服务商/API | 输入 | 输出 | 用途 |
|---|---|---|---|---|---|---|
| 唤醒 | `awake.WonderEchoPro` | 厂家固件 | WonderEcho Pro 本地串口 | 麦克风/唤醒词 | `aa 55 03 00 fb` | 唤醒检测 |
| 录音 | `sounddevice` + `webrtcvad` | 16 kHz/单声道/16 bit | 容器本地 | 麦克风 PCM | `recording.wav` | 语音段截取 |
| ASR | `workspace_asr_model` | `qwen3.8-omni-flash` | 阿里云百炼 Workspace Chat API | WAV Base64 + 文本提示 | 中文文本 | 语音转文字 |
| 视觉/意图/回复 | `siliconflow_model`、`stepfun_vllm_model` | `Qwen/Qwen3-VL-32B-Instruct` | SiliconFlow OpenAI 兼容 API | ASR 文本 + RGB 图像 + Prompt | JSON：`intent/reply/object/xyxy` | 场景理解、意图路由、目标框 |
| TTS | `workspace_tts_model` | `qwen3.5-omni-plus` | 阿里云百炼 Workspace Chat API | `reply` 文本 + 朗读约束 | SSE Base64 PCM | 文本转语音 |
| 播放 | `speech.play_audio` | 厂家二进制模块 | 容器本地 ALSA | WAV | 扬声器声音 | 播放 TTS/提示音 |

## 2. 当前配置位置

容器配置文件：

```text
/home/ubuntu/ros2_ws/src/large_models/large_models/config.py
```

当前相关配置：

```python
siliconflow_model = 'Qwen/Qwen3-VL-32B-Instruct'
stepfun_vllm_model = siliconflow_model

workspace_asr_model = 'qwen3.8-omni-flash'
workspace_tts_model = 'qwen3.5-omni-plus'
workspace_voice = 'Tina'
workspace_audio_timeout = 120
```

当前 Workspace endpoint：

```text
https://ws-lvpecbcqo3dp5bjg.cn-beijing.maas.aliyuncs.com/compatible-mode/v1
```

当前代码文件：

```text
large_models/workspace_audio.py       # ASR/TTS HTTP/SSE 客户端
large_models/vocal_detect.py         # 唤醒、录音、ASR 发布
large_models/agent_process.py        # 调用 SiliconFlow LLM/VLM
large_models/unified_assistant.py    # intent 路由、追踪/问答分支
large_models/tts_node.py             # TTS 请求和本地播放
```

## 3. 每个模型如何生成内容

### 3.1 ASR：`qwen3.8-omni-flash`

`vocal_detect.py` 使用 `sounddevice` 录音，`webrtcvad` 判断语音结束，写入 WAV。`workspace_audio.py` 将 WAV 编码成 Base64 Data URI，发送：

```text
POST {WorkspaceBaseURL}/chat/completions
```

请求指定：

```json
{
  "model": "qwen3.8-omni-flash",
  "modalities": ["text"],
  "messages": [
    {
      "role": "user",
      "content": [
        {"type": "input_audio", "input_audio": {"data": "data:audio/wav;base64,...", "format": "wav"}},
        {"type": "text", "text": "请准确转写这段语音，只返回语音识别文本，不要解释。"}
      ]
    }
  ]
}
```

输出示例：

```text
眼前有什么东西？
```

之后发布到：

```text
/vocal_detect/asr_result
```

### 3.2 视觉和意图：`Qwen/Qwen3-VL-32B-Instruct`

`agent_process.py` 接收 ASR 文本和相机 RGB 图像，通过 SiliconFlow OpenAI 兼容 API 调用视觉模型。统一 Prompt 要求输出：

```json
{
  "intent": "track|scene|chat|web_search",
  "query": "用户原话",
  "reply": "中文简短回复",
  "object": "目标英文名或空字符串",
  "xyxy": []
}
```

示例：

```json
{
  "intent": "scene",
  "query": "眼前有什么东西？",
  "reply": "眼前是一个白色蕾丝桌布，上面有一个红色小方块。",
  "object": "",
  "xyxy": []
}
```

`unified_assistant.py` 只在 `intent == 'track'` 且 `xyxy` 合法时启动追踪。`scene`、`chat`、`web_search` 只发布 `reply` 到 TTS，不移动机械臂。

### 3.3 TTS：`qwen3.5-omni-plus`

`tts_node.py` 接收 `reply`，调用 Workspace Chat API：

```json
{
  "model": "qwen3.5-omni-plus",
  "modalities": ["text", "audio"],
  "audio": {"voice": "Tina", "format": "wav"},
  "stream": true
}
```

当前使用严格朗读 System Prompt：

```text
你是严格语音朗读器。只逐字朗读用户提供的文本，禁止回答、解释、扩写、改写、总结、补充任何内容。
```

服务端通过 SSE 返回音频 Base64 分片；客户端合并后写入：

```text
large_models/resources/audio/tts_audio.wav
```

WAV 格式：

```text
24 kHz / 单声道 / 16 bit
```

最后由厂家模块播放：

```python
speech.play_audio(tts_audio_path)
```

## 4. 为什么当前选择 Tina

`Tina` 不是程序自动随机选择，也不是模型自行选择。它来自配置：

```python
workspace_voice = 'Tina'
```

选择原因：

1. 阿里云官方 Qwen Omni 文档的音频输出示例默认使用 `Tina`。
2. 官方文档将 Tina 描述为普通话甜暖女声。
3. Tina 支持中文普通话。
4. 使用官方示例值，首次接入兼容性和排错成本较低。
5. 用户听到的女声由 Workspace TTS 的 Tina 音色生成，不是 SiliconFlow 生成。

Tina 对应官方描述：

```text
音色名：甜甜 Tina
特点：甜、暖、自然
```

参考：

```text
https://help.aliyun.com/zh/model-studio/omni-voice-list
https://help.aliyun.com/zh/model-studio/qwen-omni
```

## 5. 可选音色

阿里云 Qwen3.5-Omni 文档提供多种 `voice` 参数。当前普通话可优先考虑：

| voice 参数 | 中文音色名/特点 | 适合场景 |
|---|---|---|
| `Tina` | 甜暖女声；当前值 | 默认助手、亲和交互 |
| `Serena` | 温柔小姐姐 | 安静、柔和播报 |
| `Ethan` | 标准普通话，部分北方口音；阳光温暖 | 信息播报、机器人助手 |
| `Cherry` | 阳光积极、亲切自然小姐姐 | 活泼助手 |
| `Maia` | 知性与温柔 | 知识问答 |
| `Momo` | 撒娇搞怪 | 娱乐场景，不建议默认机械臂 |
| `Chelsie` | 二次元虚拟女友 | 角色化交互 |
| `Jennifer` | 电影质感美语女声 | 英语为主场景 |
| `Katerina` | 御姐、韵律感强 | 角色化播报 |
| `Ethan` | 普通话、北方口音、活力 | 稳定中文播报 |
| `Nofish` | 不翘舌音设计师风格 | 特定风格中文 |
| `Dylan` | 北京话 | 北京方言场景 |
| `Sunny` | 四川话 | 四川方言场景 |
| `Jada` | 上海话 | 上海方言场景 |
| `Kiki` | 粤语 | 粤语场景 |

官方文档音色列表还包含：

```text
Cindy, Liora Mira, Sunnybobi, Raymond, Theo Calm, Harvey,
Evan, Qiao, Wil, Angel, Li Cassian, Mia, Joyner, Gold,
Ryan, Aiden, Mione, Sohee, Lenn, Ono Anna, Sonrisa, Bodega,
Emilien, Andre, Rocky, Marcus, Peter, Eric 等。
```

具体可用音色受以下因素影响：

- 模型版本。
- Workspace 地域。
- 业务空间权限。
- API Key 权限。
- 官方音色列表当前版本。

因此不能仅凭文档保证所有 voice 在当前 Workspace 都可用。修改配置后应先做单句 TTS 测试。

## 6. 选择建议

推荐顺序：

```text
Ethan   稳定、普通话、信息播报清楚
Serena  温柔、女声、自然
Tina    当前默认、甜暖、官方示例
Cherry  阳光、亲切
Maia    知性、温柔
```

机械臂默认建议：

```python
workspace_voice = 'Ethan'
```

理由：普通话清晰，信息播报辨识度高，不像角色音色。若偏好女声亲和感，继续使用：

```python
workspace_voice = 'Tina'
```

## 7. 重要限制

### 文本模型和语音模型不是同一个输出阶段

当前链路是：

```text
SiliconFlow Qwen3-VL
    -> 生成 intent/reply JSON

阿里云 qwen3.5-omni-plus
    -> 接收 reply
    -> 生成 TTS 音频
```

所以：

- `reply` 的内容由 SiliconFlow 视觉模型决定。
- 女声和音频由阿里云 Workspace TTS 模型决定。
- 如果 TTS 请求没有严格朗读约束，Omni 模型可能把 reply 当成用户问题并扩写。
- 严格朗读 Prompt 已加入；后续可增加返回文本校验和失败重试。

### 联网搜索当前未接入

`web_search` 目前只播报：

```text
联网搜索功能尚未配置。
```

需要后续增加搜索 API 和结果总结链路。
