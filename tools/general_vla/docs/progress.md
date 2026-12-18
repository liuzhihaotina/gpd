# 进展跟踪（general_vla）

## 2026-12-11 立项日
- 20:08 P0 环境审计过：5070 Ti 16.6GB / 驱动 595.112 / torch 2.10.0+cu128（系统 py3.10）sm_120 算子 OK / 磁盘 805G。
- 20:10 P1 代码：官方 openpi vendored @215abfb（tarball sha256 20fc3775…）。发现 org 名是 Physical-Intelligence（带连字符），SLA fork serve_policy 旧版无 PyTorch 识别。
- 20:12–20:51 权重通道探索：GCS 直连 26KB/s（弃）；代理 HF CDN 725KB/s 单连接；**hf-mirror 直连 ~2MB/s 单连接、8 线程聚合 ~8MB/s（选定）**。发现 lerobot/pi05_droid（HF 官方移植，fp32 15.4GiB，配置与 openpi pi05_droid 一致：chunk15/gemma2b+300m/10步/quantile）。
- 21:0x 事故：pkill 只杀 bash 脚本名，python worker 孤儿继续写 → 新旧两组 worker 同写 part 文件致损坏（8GB→1.2GB）。教训：**杀后台脚本要按进程组/PID 全清（bash+python+curl），脚本加 flock 防重入**。
- 21:5x 事故2：curl `-a` append + `-r` range + CDN 重定向组合下 part1/2 被截断/错位（根因未完全定位）。改**整段重下（-o 截断式）+ 尺寸校验**，保留已完成 6 段。
- 22:27 **05 完成**：model.safetensors 16573760032B，sha256 684c8b20… 校验过。norm_stats 取 GCS 官方原件（4460B）。
- 20:3x–22:2x 环境：torch 2.7.1+cu128 两次败于 cusolver 下载损坏（12-09 教训重演）→ 回退 2.10.0+cu128；uv 直下大 wheel 直连/代理均频繁 TLS unexpected-eof → **04b 逐 wheel curl 断点续传+尺寸校验+本地安装**（进行中）。venv py3.11 + openpi 依赖 100 包已装（漏 augmax 已补）；transformers 4.53.2 补丁已打（--remove-destination 防 uv 缓存污染）。
- 待办：P3 自定义 transforms + 离线对照 → P4 断网停臂演练 → P5 真机小样本。

## 2026-12-11 晚 P2/P4 本地完成
- 04b 全套 wheel 经 **tuna（nvidia 依赖，1.5MB/s）+ aliyun（torch cu128 本体）** 落地，venv py3.11 torch 2.10.0+cu128 sm_120 冒烟过。lerobot 钉 git rev 0cf8648（0.4.x 结构变了）。
- **06 转换：813/813 键全匹配，0 缺失 0 形状差**，lerobot fp32 → openpi bf16 7.0G（/home/dir/models/pi05_droid_pytorch）。lerobot 移植确为忠实转换。
- **07 Q3 基准（batch1, warmup3, n20, torch.compile max-autotune）**：
  - 峰值显存 **6.97 GiB**（smi 含 ctx ~9.4GB）——gate <14GB 过，余量充足。
  - 单帧延迟：**10 步 83–89ms，3 步 69–74ms**——gate <500ms 大幅过，~12Hz 重规划可行（留言板估 200–300ms，实测快 3 倍+）。
  - 拆分（eager 192ms 口径）：**前缀 62.5ms 主导，去噪 10.4ms/步**；compiled 去噪 ~2.1ms/步（10vs3 差值推导）。
  - **修正留言板假设：10→3 步仅省 ~17%（前缀是瓶颈），不是 3 倍**。默认保持 10 步，除非质量对照证明 3 步够用。
- **08+09 websocket 全链路冒烟过**：serve_policy :8000（norm_stats 从 checkpoint assets 加载），openpi-client 往返首帧 13.6s（compile 预热）→ 稳态 91ms，actions (15,8) 绝对关节弧度。
- P3 映射文档已写（docs/plan/P3_动作接入对齐.md）：DROID 绝对关节语义/单腕相机 mask 改 False/脉冲映射/夹爪两点标定。

## 通道速度备忘（本机实测）
| 通道 | 速度 |
|------|------|
| hf-mirror 直连（CDN xet） | ~2MB/s 单连接，8 线程 ~8MB/s |
| GCS 直连 | ~26KB/s（弃） |
| 代理 7890 → HF CDN | ~725KB/s 单连接 |
| 代理 7890 → PyPI/pytorch | ~200KB/s 单连接，uv 多连接可用但大 wheel 易断流 |
| pytorch.org 直连 | ~1.2MB/s 但大文件频繁 TLS 断流 |
| **tuna PyPI 镜像直连** | **~1.5MB/s 单连接，nvidia wheel 全套首选** |
| **aliyun pytorch-wheels 镜像** | **有 cu128 本地版 torch wheel，直连快** |
| pythonhosted 直连 | ~9KB/s（限速，弃） |

## 2026-12-12 回执处理
- 留言板新址 https://tina.tailc338e7.ts.net:8443（Tailscale 域名+TLS；Windows 换网段致昨日 LAN IP 不可达）。访问需 --noproxy '*'（shell 全局代理 env）。
- Windows 回执（v22）：方案确认；P2 判据 ≤14GB/≤400ms → 我们 6.97GiB/83ms 大幅过，直进 P3；10→3 步掉 MAE 则保 10 步（我们已默认保 10）；断网停臂 P4 硬前置。
- Hailo VLM 调研回执：官方预编译 HEF 成立（Qwen2-VL-2B 7.13tok/s 等），REST 只支持 LLM、单模型独占、DRAM 档位限制；低频语义层定位与立项一致。转录 docs/research/hailo_vlm_windows_2026-12-11.md。板卡实测归端侧。
- ours20a 更正：Windows 称只在云端——本地副本实在（11-30，params 6G，norm_stats sha256 abf2c399…），git 1973cc2 本地 JAX 教师 878 帧评测为证。核实文档 docs/plan/ours20a_本地副本核实.md。P3 对照全本地。
- 230 回帖 v23 写入成功（X-Base-Version:22 冲突保护，原文保留）：P2 结果+ours20a 更正+Hailo 确认+P3 进展。
- P3 零样本对照完成（10 脚本，885 帧，95ms/帧端到端）：chunk0 MAE 168.8 pulse vs 教师 8.3（20 倍，跨本体预期）；方向一致率 ID4 肘 84% / ID3 腕俯 70%（接近段意图部分迁移），ID5/ID6/夹爪 ≈ 随机。判定：零样本不可用，LoRA 后训练才兑现；决策点=是否上云 LoRA。详见 docs/plan/P3_零样本对照结果.md。
- P3 base 对照完成（11/12/13 脚本，同 885 帧）：base MAE 128.0 < droid 168.8（droid 偏置证实）；ID3/ID4 方向两者相同（先验来自预训练）；夹爪 base 60% vs droid 37%。零样本不可用判定对 base 同样成立。**LoRA 起点应选 pi05_base**。base horizon50 进程内 147ms/帧、峰值 6.97GiB。详见 docs/plan/P3_base对照结果.md。
- lang1 训完（2:42h，loss 0.083→0.0038）+ 评测（980 帧 edge60 同帧对照）：generic MAE ours20a 9.5 vs lang1 11.7；措辞稳定性 5.1 vs 9.7；接地度 4.8 vs 10.0。lang1 5000→9999 平台（12.4→11.7）→ 欠训非主因。判定：语言多样 LoRA 在本数据规模全劣，语言进策略但未接地（扰动非语义）。Kairos gate「换措辞失灵」成立 → 下一步最便宜前置：teacher 新物体 20trials×3 物体真机 OOD（用户执行）。详见 docs/plan/lang1_评测结果.md。
- 2026-12-12 云磁盘清理：清单 /home/dir/log/cloud-registry.md。已清本会话产物 lang1/5000(8.9G)+abort 空目录+误启 wandb，数据盘 94%→88%（余 20G）；证据 JSON 存 docs/results/（提交 a1ecfcb）。对方产物未动，待协商项见清单 §4。**用户指示：不用写留言板**，协商由用户转对方会话；此后板上写入先问。
- 2026-12-12 Tailscale 直连判定（宿主机会话回传 /home/dir/log/reply-tailscale-direct-20261212.md）：**不可行**，230 对称 NAT（MappingVariesByDestIP:true，无 UPnP）+ tina 热点 CGNAT（Endpoints:None），15/15 ping 全 DERP(hkg)。单向端口映射收益 0，弃。治本=tina 回 192.168.1.x WiFi（同网段直连 RTT<2ms）。次选=客户端 ≥20s 超时+连接复用（client.ts 已改 30s/20s，待 /reload）。16:10 实测首连已好转 1–2s/total 5–6s，但随后链路再断（curl 30s conn 失败）——热点波动，非配置。mihomo 未劫持 tailscale（已排除）。裸 IP 不行（Tailscale Serve 按 SNI 分流，必须 MagicDNS 域名）。
- 2026-12-13 目标澄清：不是「抓任意物体」而是**完成任务**（放 A 到 B 左侧、从人手接物放 D）。对账：①抓取有部分数据；②搬运③放置④空间关系接地 **均 0 集**（857 集止于 lift，place_back 是脚本 IK；meta 无 target/relation；prompt 无语义控制）。结论：卡点=数据不是底座，Kairos 变不出没采过的动作段。路线见 docs/plan/通用任务缺口与路线.md：A 组合式（学到的 grasp + 脚本搬运放置 + VLM 接地，1–2 天）先跑；B 端到端需新数据格式（target_object/relation/target_xy）+ ≥90 集；⑤人手接物只做静态递物，动态交接明确排除（无力/触觉闭环）。原 Kairos gate 框架过窄，已并入。
- 2026-12-13 Kairos 后训练成本核算（联网核实 docs/TRAINING.md + example_lerobot.py + 论文 HTML）：官方 16×A800-80G / global 256 (16/卡) / 15k 步 / 448x256 / horizon32@30Hz / 仅训 DiT 5.29B / 每 step-N 训练状态 120GB。官方未公布 wall-clock；按 FLOPs 自算 15k 步 @16 卡 = 49–98h（MFU 50–25%），785–1570 GPU·h → **¥7.8k–13.4k**（6k 步约 ¥3.2k–5.4k）。此前记的「约 11h / ¥700–1100」无来源、偏低约 5 倍，已作废。磁盘需 1TB 级。数据匹配问题：现有 857 集仅 10 步（< horizon 32）、单任务、3 相机 vs 示例 1 相机、OmniUAS 映射需手写。详见 docs/plan/Kairos训练成本核算.md。
- 2026-12-13 多样任务采集工具链落地（docs/plan/多样任务采集设计.md）：5 任务（place_side/place_in/push_side/stack/handover_static）×40 集；字段由轨迹反推不需要手填（close/lift/transport/release/air_grasp 由 ID1+FK 判定，target_xy_mm 取释放时 FK）。脚本：21_collect_task.sh（采集驱动）、22_build_task_dataset.sh（合并→task_map→标注→验收门→可选 LeRobot）、annotate_task_episodes.py（阶段判定+验收）、relabel_tasks.py（每集独立任务串写回 LeRobot）。已用现有集冒烟验证：抓取集被判 place_side 缺 release（正确），manual 集能测出 close/lift/air_grasp 与 grasp/target xy。修正：ID2 是腕滚不是缺失关节，缺的是腕侧摆。
- 2026-12-13 Kairos 成本核算 v2（找到官方实测锚点 EXAMPLES.md:134「2.6 s/step on 32 A800, 11h for 15000 steps」= **352 GPU·h/15k 步**）：batch 64→¥2.5k–4.2k，8 卡 43h、32 卡 11h（成本不变，卡数只影响墙钟）；默认 batch 256 约 4× → ¥9.8k–16.8k。**关键发现：加载器 windows=n-horizon，且 horizon 必须 16 的倍数；我们 857 集行数 min4/中位16/max48 → H=16 只有 1829 个窗口、H=32 只有 75 个**，15k 步=500+ epoch 必过拟合 → 真实可用 2k–4k 步（47–94 GPU·h，¥330–1,130）。官方无 LoRA 选项，只训 DiT 5.29B、文本+VAE 冻结。三路相机支持但 448×256 像素预算固定：3 路每路≈149×256（腕部横降采样 5.7×），建议 2 路。零样本真机不可行（UAS→6 维映射必须用我们数据算 stats），离线探针可行（¥20）。
- 2026-12-13 Kairos 推理开销与压缩（官方 INFERENCE.md 核实）：**BF16 推理约 30GB 显存**（DiT 5.29B=10.6GB + 文本编码器 Qwen3.5-9B=18GB + VAE 2.8GB），加激活实测门槛 32–36GB → 5070Ti 16.6/4090 24 都不行，5090 32 临界。延迟官方 A800 0.5–0.7s（5步，含文本，1视角）。压缩排序：①文本编码器按指令缓存 embedding 后卸载（-18GB，零风险，唯一让 16GB 能跑的必要步）②VAE 不驻留（-2.8GB）③DiT W8（10.6→5.3GB，延迟1.5-2×，官方无量化工具需自建对拍，验收口径 MAE 涨幅 ≤0.4 pulse）。**蒸馏收益最差**：容量非瓶颈已由 12-04 实验否定（w128≈w192），教师先验转学生需海量 rollout。**最实际的"压缩"是分层**：Kairos 当 System 2（1Hz 任务分解）+ π0.5/30M 学生当 System 1 执行。详见 docs/plan/Kairos推理与压缩.md。
- 2026-12-13 决策归档：`docs/plan/决策记录_SLA而非Kairos.md`（ADR 形式）。结论：通用任务基座继续用 SLA_base/π0.5 3B，Kairos 挂起。理由六条（推理 30GB vs 6.97GiB、延迟 0.5-1Hz vs 3-10Hz、成本 ¥2.5k-4.2k vs ¥10 级、现有数据仅 1829 窗口 @H=16、三路相机压成 149×256、零样本也需我们数据做映射）+ SLA 六条。撤回条件四级（H2 ¥10 → 离线对拍 ¥20 → 最小后训练 ¥330-1130 → 完整 ¥2.5k-4.2k），另加两条独立触发（需要世界模型/任务级 zero-shot 始终不出现且采集不可承受）。附本次修正的四处错误留档。
- 2026-12-13 12:05 ADR 与并行会话的 `多样任务采集设计.md` 对齐：H2 执行计划以该文档为准（5 类 × 40 集、每类 ≥35 验收、T4 stack 留出零演示），ADR 只保留判定门槛与撤回条件，不重复定义任务/字段/工具链。
- 2026-12-16 采集数据更新：训练集 **864 集 / 13815 转移**（抓取 857 + place_side **7**）；新增 20261216_180414（Δy=+53mm）、20261216_182215（Δy=+80mm），两集阶段完整、关系校验通过。排除 44 集（含 20261215_220940 收尾误判又放回拖动木块）。place_side 距验收门 35 集还差 28。
- 2026-12-16 基座调研归档：`docs/research/基座模型选择记录_2026-12-16.md`。SLA_base/π0.5 3B 仍为当前主线；下一任换基座首选 InternVLA-A1.5（组合绑定真机证据最直接），SageVLA-A2 作为上限制备；SLA 保留为 3D/动态/人手交互强对照。A1.5/Sage 尚未适配或训练；配对采集方案（8 组合×5=40 集，绿→红留出）待确认。
- 2026-12-16 晚采集数据更新：训练集 **870 集 / 13986 转移**（抓取 857 + place_side **13**）；新增 202542（Δy=+78.5）、203405（+71.5）、203922（+70.1），三集阶段完整、关系校验通过、松爪均一步到 411。排除 45。pending 203247（Ctrl-C 中止，5 步，已写 README）。place_side 距 35 集还差 22。另：195332 起点自动检测 Δy=+33.8（A 已在 B 左边），待用户决定是否剔除。
- 2026-12-14 机械臂健康检查（用户报开机呜呜响）：通信正常（6 轴位置可读）；静止/到位回读抖动 std 0.0–0.54 pulse，与 11-14 基线（ID1 std 0.31）同量级 → **反馈无 hunting/嗡叫**；Pi `throttled=0x0` 无欠压；dmesg 无 USB/串口错误。**结论：关机命令不是呜呜响的新增原因**（stop_ros.sh 的 kill -9 是 Hiwonder 自带；舵机断电前保持扭矩、断电才坠，与旧硬断电机械过程相同）。总线电压读不到（node 里 get_voltage 被注释）、temp/torque 读返回 None → 供电 sag 无法用软件确认，需万用表或听哪一轴。呜呜响更可能是**反复 ~10cm 断电坠落造成的齿轮磨损/开机保持负载**。已加 `25 --park-low`：断电前把抓取点降到离桌 ~30mm，坠落从 ~10cm 减到 ~1cm。
- 2026-12-16 195332 起点争议定论：用户肉眼判「斜左上（Δy=+33.8、前后差 78mm）不算已在左边」，**保留该集**；起点 already_left 阈值 30→60mm（与放置带 60–80 同口径），annotate/开跑提示/操作卡同步。place_side 13 集全部有效。
- 2026-12-17 采集数据更新：训练集 **873 集 / 14080 转移**（抓取 857 + place_side **16**）；新增 122548（Δy=+60）、123742（+74）、181325（+72），16/16 合格、关系校验通过。修 annotate 松爪判据：夹持值改用历史峰值（人工可能分多次 c 才夹实，454→470→518，只看 close 后 5 步会低估 → 411 不达 470−60 误判 missing:release）。place_side 距 35 集还差 19。采集会话仍在跑（21 目标 2 集）。
- 2026-12-17 晚采集更新：训练集 **875 集 / 14133 转移**（抓取 857 + place_side **18**）；新增 211346（Δy=+54.4）、211852（+72.5）。修 annotate 松爪判据：阈值 60→30（211852 夹持 517→松到 463 只降 54，夹爪已张开、木块已放下，旧阈值误判 missing:release）。place_side 18/18 合格，距 35 还差 17。
- 2026-12-17 采集收尾更新：训练集 **877 集 / 14173 转移**（抓取 857 + place_side **20**）；新增 212455（Δy=+66.8）、212922（+56.8），20/20 合格、关系校验通过。place_side 距 35 集还差 15。
- 2026-12-17 21:55 采集更新：训练集 **879 集 / 14223 转移**（抓取 857 + place_side **22**）；新增 214508（Δy=+58.9，dx=+23.0，起点 Δy=-90.5）、215108（Δy=+44.4，dx=+15.1，起点 Δy=-18.7），22/22 合格、关系校验通过。近处 B 2 集、中 11、远 9；距 35 还差 13（推荐补近 9、远 3、中 1）。
- 2026-12-18 采集更新：训练集 **887 集 / 14454 转移**（抓取 857 + place_side **30**）；新增 8 集（070341/071407/071904/072738/121722/122350/122920/123325），30/30 合格、关系校验通过；B 分布 近 8 / 中 13 / 远 9，距 35 还差 5（补近 3、远 2）。pending 124616 采集进行中。
- 2026-12-18 午间补采更新：训练集 **888 集 / 14483 转移**（抓取 857 + place_side **31**）；新增 124616（Δy=+74.7），31/31 合格、关系校验通过。place_side 距 35 还差 4。
- 2026-12-18 13:36 采集更新：训练集 **892 集 / 14597 转移**（抓取 857 + place_side **35**）；新增 131456（Δy=+84.8）、132101（+84.9）、132607（+76.4）、133207（+74.2），35/35 合格、关系校验通过；**验收门 GATE: PASS（35/35，首轮目标达成）**。B 分布 近 9 / 中 13 / 远 13；落点 60–80mm 且对齐 20/35。下一步：云上 LoRA（SLA_base）→ 真机 10 次正任务验证 → 交换红绿零样本测试。
- 2026-12-18 [place_side 首轮试训决策](plan/20_训练与评测/place_side首轮试训决策.md)：先验证 SLA_base LoRA 的完整抓放，不等其他任务、不直接套用 MOPD。拟按整集划分放置 30 训 / 5 验，三路齐全旧抓取 220 训 / 60 留作回归，按窗口 70:30 混采。已核对数据与本地采样器；新导出、补齐掩码、放置执行闭环尚待落实，未开训。
- 2026-12-18 19:45 **place1 开训**（云 27346，RTX 5090 32G）：按决策从 SLA_base 起 LoRA，独立目录 `/root/autodl-tmp/sla/place1/`。数据按整集分源导出：place 30 训 / val 5 验 / grasp 220 训 / edge 60 回归，共 315 集 / 1278 文件 sha256 校验通过；三路图完整、指令与动作往返核对通过。训练 batch 8、H=50、state dropout 0.25、放置:抓取=70:30，本地逻辑检查 800 窗实测 place=69.25%、dropout=25.12%；训练时显存 30.1G，约 1.2s/step；20:32 完成 2000 步（500/1000/2000 compact ckpt 各约 4.6G）。离线评估（同新统计与 10 步去噪，仅作冒烟、不等于真机成功率）：val 5 集/134 帧 MAE 30.79/23.08/13.49 pulse，ID1 82.90/47.75/25.44；edge60 旧抓取回归 60 集/980 帧 MAE 31.68/21.88/16.02 pulse（顺序 500/1000/2000），2000 为当前最佳。20:50 导出 2000 步 full params（6.3G，`restore_params` 校验通过），数据盘余 19G。真机尚未验证，下一步需放置执行闭环后按决策固定 10 个新摆位测试。

- 2026-12-18 22:05 place1 本地推理准备完成：云 2000 步权重通过 trainable_bf16（699M）合并到本地 ours20a 冻结底，生成 `/home/dir/models/place1_2000/params`（5.9G）；新增 `serve_place1.sh`（本地 :18001，JAX，13.5G 显存）和 `src/place1/run_place.py`（三路相机/6D state/模型直驱/释放停止/安全护栏/`--run` 门控），本地 5 集 val 回放 MAE 12.65/13.17/12.41/13.97/13.98 pulse，与云端 2000 回放一致；fake-channel 单测通过。尚未做真机画面 dry-run 或动臂。

- 2026-12-18 22:07 真机 dry-run 首次失败：`camera_obs` 已包 `images` 又被 `infer` 外再包一层，websocket 客户端把 dict 当图像报 TypeError（未动机械臂）。已修 `run_place.py`：camera_obs 返回内层三相机 dict；fake obs/真机同接口检查通过。待用户重跑 dry-run；首次还看到 ID1=220（非 HOME 300），建议先预检回 HOME（夹爪张开到 300）再做 dry-run。
