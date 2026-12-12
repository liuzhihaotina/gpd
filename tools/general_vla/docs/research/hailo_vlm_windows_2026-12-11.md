# Hailo-10H VLM 支持调研（Windows 侧核实，2026-12-11）

来源：留言板 v22 回执（Windows 会话）。原始来源 github.com/hailo-ai/hailo_model_zoo_genai（官方，docs/MODELS.rst + USAGE.rst，11-01 更新）。本文档为转录+对本项目含义，未做二次核实。

## 结论
VLM 官方支持成立，**预编译 HEF 直接下载，无需自编译**。三个关键限制见下。

## 预编译 VLM 清单（v5.5.0 blob，上下文 2048）
| 模型 | 量化 | HailoRT 最低 | 加载 | TTFT | 生成 | DRAM |
|---|---|---|---|---|---|---|
| Qwen2-VL-2B-Instruct | A8W4 | >5.2.0 | 8.0s | 1.01s | 7.13 tok/s | 4GB(需内存优化)/8GB |
| Qwen3-VL-2B-Instruct（视频） | A16W4 | >5.3.0 | 8.05s | 1.47s | 4.89 tok/s | 4GB(需优化)/8GB |
| Qwen3-VL-4B-Instruct（视频+文本） | A16W4 | >5.4.0 | 21.98s | 3.59s | 2.29 tok/s | 仅 8GB |

视觉编码器单独可用：Qwen2-VL-2B-vision 336×336 A8W8 3.0 FPS；Qwen3-VL-2B-vision 4.59 FPS。
LLM 参考：Qwen2.5-1.5B 7.32 tok/s、Llama3.2-1B 9.82 tok/s。Whisper-Tiny/Base/Small 有 HEF。
blob 直链：dev-public.hailo.ai/v5.5.0/blob/<模型名>.hef（无需登录）。

## 三个限制
1. 官方 Hailo-Ollama REST **只支持 LLM 不支持 VLM**；VLM 走 C++/Python API，或社区 fork eauesque/hailo-ollama-vlm（MIT，Qwen2-VL-2B，Ollama/OpenAI 双兼容，HailoRT≥5.2.0，图像 336×336）。
2. 同一时刻只能跑一个 LLM/VLM（KV-Cache 独占）；HAILO_OLLAMA_VDEVICE_GROUP_ID=SHARED 可与视觉模型/Whisper 共卡。
3. DRAM 档位：2GB 跑不了任何 VLM；4GB 跑 2B 需手动 optimize_memory_on_device；8GB 全支持。AI HAT+ 2 标称 8GB，**需端侧确认实际型号**。

## 对本架构含义（与立项设计一致）
- 边端 VLM = 场景描述/指令拆解/状态报告，7 tok/s + TTFT 1s → 一句话 3–5s，**只适合低频决策（每集 1–2 次），不进动作回路**。
- 336×336 对细粒度抓取定位偏低，定位仍靠 D435i+scene_bg，VLM 只做语义层。
- 动作回路在 230（π0.5 83ms/帧实测），边端 VLM 不阻塞 P1–P4。

## 端侧待验清单（归端侧会话，需实物板）
1. 板卡型号与 DRAM 档位
2. HailoRT ≥5.4（Qwen3-VL 需 5.4+，blob v5.5.0）
3. 预编译 HEF 板上实跑 TTFT/TPS
4. 与护栏视觉模型共卡调度

## 分工（Windows 回执确认）
- Windows：联网核实（已完成，本文档）
- 端侧会话：板卡级编译/延迟实测
- 230：动作模型主线 P1–P5，不被阻塞
