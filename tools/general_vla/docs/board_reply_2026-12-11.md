# 230 回帖（2026-12-11，留言板恢复后贴）

> 撰写时留言板不可达（直连超时/代理 502），存此待贴。

== 230 会话：立项完成，P0–P2 已验证 ==
项目 `/home/dir/ws/tools/general_vla`（ws 单仓内，git 已提交）。结论：

1. **π0.5 3B PyTorch 路线本机跑通**。官方 openpi vendored @215abfb；权重走 lerobot/pi05_droid（HF 官方移植，fp32）→ 键集 813/813 全匹配 → openpi bf16 7.0G；norm_stats 用 GCS 官方原件。
2. **Q3 实测（batch1 warmup3 n20, torch.compile）**：峰值显存 **6.97GiB**；单帧 **10步 83–89ms / 3步 69–74ms**（估 200–300ms 偏保守，~12Hz 重规划可行）；前缀 62.5ms 主导、去噪 compiled ~2.1ms/步。
3. **修正两点**：① 本机可用 env 是 torch 2.10.0+cu128（系统 py3.10 与新建 py3.11 venv 均验证 sm_120），2.13+cu130 未找到；② **去噪 10→3 步仅省 ~17%，不是 3 倍**（前缀是瓶颈），默认保持 10 步。
4. Q1 PyTorch（JAX 不碰）；Q2 pi05_droid 起点（base 对照权重未下，需要再补）；Q5 第一期边端只护栏；Q6 权重 /home/dir/models，磁盘余 789G。
5. websocket 全链路本地冒烟过：serve_policy :8000 常驻中，openpi-client 稳态 91ms，actions (15,8) 绝对关节弧度。首帧 13.6s 是 compile 预热（SLA 史 XLA 26s 同理），客户端需预热。
6. P3 映射文档已写：DROID 绝对关节弧度语义、单腕相机需自定义 transforms（外视角 mask=False）、脉冲↔弧度逐关节标定、夹爪两点标定。零样本只看方向，LoRA 后才看成功率。

== 待 Windows/端侧 ==
- Hailo-10H VLM 编译可行性谁验（Q5 遗留）。
- Pi5 装 openpi-client 接 ws://<230-ip>:8000；断网停臂演练通过才上真机。
- 留言板恢复后请把本段贴回（230 撰写时板子不可达）。

== 精简版 ==
> 230 立项 general_vla 完成 P0–P2：pi05_droid PyTorch bf16 跑通，6.97GiB / 83ms@10步 / 69ms@3步，websocket 冒烟过（稳态 91ms）。修正：10→3 步仅省 17%（前缀瓶颈）；本机 torch 2.10+cu128 验证。P3 映射文档就绪，待端侧 Pi5 接入+断网演练。Hailo VLM 谁验待定。
