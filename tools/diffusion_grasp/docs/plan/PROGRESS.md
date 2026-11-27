# 进展跟踪（唯一活文档）

> 规则：做过的结论进第二节，没解决的进第三节，下次怎么做进第四节（每条带命令）。
> 更新于：2026-11-23 22:30

---

## 一、目标与判据

```text
最终目标   抓任意物体（没见过的形状 / 颜色 / 材质）
当前能力   6 种已采物体稳定（6/6，6.0 步）
           未采物体：横向会跟（模型自己转 ID2 +150 pulse），但高度会压过头
成功判据   3 个未采物体、九宫格任意点，成功率 ≥ 2/3
```

边界（已排除，不再投入）：

```text
再训全参               ours7/ours8 两轮均无提升
再堆同物体数据          边际收益 ≈ 0
点云 / 手眼标定做主控    三次尝试均失败
硬件 ID5 硬编码地板      用户采集时 ID5 本来就常低于 300
5 集定版本              改 ≥6 集且同日完成
```

---

## 二、已做且有结论（可依赖）

| # | 结论 | 证据 | 状态 |
|---|---|---|---|
| 1 | 推理端混合有效 | BLEND=0 4/6 → BLEND=4 6/6；再验 6/6，步数 7.9→**6.0** | ✅ 默认 BLEND=4 |
| 2 | 混合票数上限曾是 bug | `--blend` 只删过期键没限票数；改后带回归测试（`1ab8964`） | ✅ 已修 |
| 3 | 全参训练无收益 | ours7 过拟合；ours8 与 LoRA 打平 | ❌ 不再做 |
| 4 | 闭爪高度与示范一致 | 577 集示范 h 中位 41.5 mm；模型 38.8 / 46.3 mm | ✅ 不用改 |
| 5 | "闭爪偏高"是假警报 | 当时拿相机顶面比 FK 高度，两个零点不同 | ✅ 已纠正 |
| 6 | 深度测绝对高度不可用 | 深度带 σ<1 mm，但随取样几何漂 ±4 mm | ❌ 只当提示 |
| 7 | 背景差分认物体有效 | 物体中心 σ 29.9 px → **2.3 px（≈1.1 mm）** | ✅ 已落地 |
| 8 | 贴物闭环伺服不可行 | 手指遮挡：ID6+25 时指尖跳 185 px，探测增益 ≈0 | ❌ 放弃该形态 |
| 9 | HOME 位大角度修正不可行 | 增益 0.15–0.20 mm/pulse，修 42 mm 要 280 pulse | ❌ 放弃 |
| 10 | "系统性偏 42 mm"被推翻 | 偏移实验 +7→−19.3、+9→+27.4（2 pulse 差 47 mm） | ✅ 是跑间方差 |
| 11 | 长条物体的误差指标曾是错的 | 用"到中心"会把夹在端头报成偏 63 mm；改为"指尖到最近处" | ✅ 已修 |
| 12 | 未采物体横向其实不差 | 5 次重复：指尖到物体最近处 5.8–12.5 mm（中位 8.6，σ 2.9），5/5 达标 | ✅ 横向非瓶颈 |
| 13 | 模型会跟着物体横向转 | 物体在 u=170（很靠边）→ ID2 转 499→650（+150 pulse ≈54°） | ✅ 有空间反应 |
| 14 | **高度被"宽度"误导** | 软管 12 mm 厚 → w=44–49（示范 81–117）→ 被判"远" → 压到指尖 z 8–13 mm | ❌ 待修 |
| 15 | 空夹后不该放回 | 夹爪闭合着下降会压物体；已改成空中张爪 | ✅ 已修 |
| 16 | 空夹阈值曾是 610 | 细物体夹住时 ID1 600–620 被误判空夹；改 628 | ✅ 已修 |
| 17 | 摆位左右提示曾反了 | 按提示挪 5 cm，u 203→145，偏差变大 | ✅ 已修 |
| 18 | 规划走位没绕过限幅 | "单步 266 pulse"实为连走 5 个航点，每个 chunk=20 | ✅ 假警报 |

---

## 三、未解决

```text
① 高度：模型把"细"读成"远"，一路下压到桌面（今天两次压桌，一次空夹）
② 几何通道（乙）受数据限制：只有 165/577 集有 D435i 帧，掩码算不全
③ 换机器后需要重新验证一次端到端（推理服务 + 真机通道）
```

---

## 四、下次开工（按顺序，每条带命令）

### 第 1 步 · 修高度（优先，不动硬编码）

思路：**用当场测出的物体高度限制下探**，而不是写死 ID5 或 z。

```text
① 机械臂在 HOME（物体没被挡）时，背景差分 + 桌面线测出物体顶面高度 h_obj
② 下降中用 FK 高度模型算指尖高度 h（h = 0.88·z_fk + 16.8）
③ 允许下到 h ≥ h_obj − 15 mm，再低就停
   · 软管 h_obj≈12 → 允许到 −3 mm（贴桌）
   · 40 mm 方块 h_obj≈40 → 允许到 25 mm
```

需要写 ~60 行（`run_v2` 加 `--clamp-by-object-height`），用到的工具已就绪：

```bash
python3 scripts/scene_bg.py --objects          # 看到 h_obj 的来源（深度 + 桌面线）
python3 scripts/tip_height.py --here           # 看到 h 的来源
```

判据（跑 3 集未采物体）：不再出现「指尖 z < 15 mm」，且至少 2/3 抓住。

### 第 1 步 · 乙-B：把物体高度做成 state 通道（已选，替代原来的"限下探"）

**不选乙-A 的原因**：语言提示需要人手测一次高度再发进去，不能自动化。

**做法：多一维 state = 物体顶面高度（mm）**

```text
训练侧   每个 episode 的物体名 → 高度查表（data/object_heights.json）
         缺表的物体用 30 mm 兜底，并记进日志
推理侧   HOME 位自动测一次（背景差分 + 桌面线，σ≈1 mm），不需要人
         测失败 → 发 30 mm 兜底并打标记（不阻塞）
```

**为什么这个绕开了"只有 165/577 集有 D435i 帧"**

```text
不需要逐帧掩码，只要"这个物体多高"一个标量；
训练用类别表，推理用当场测量，两者差 ≤4 mm（测量偏差），可接受
```

**改动的文件（预计 1 天）**

| 文件 | 改动 |
|---|---|
| `data/object_heights.json` | 新建：16 个物体的高度（用 measure_height 量，或按名字） |
| `scripts/to_lerobot.py` | `state_from()` 末尾追加 `height/1000`，6 维 → 7 维 |
| `scripts/run_v2.py` | 开局测 h_obj，拼进 `joint_state`；写进 result.json |
| 训练 | 从 ours6 续训 5k（`state` 多一维，openpi 会 pad 到 action_dim，配置不用改） |

**验证顺序**

```text
① 重建数据：build_dataset.py → to_lerobot.py（约 20 分钟）
② 离线 51 集：per-step ID4/ID5 不比 ours6 差 30%
③ 真机 3 集未采物体：看闭爪时 ID5 与指尖 z
   判据：不再出现「指尖 z < 15 mm」且 ≥2/3 抓住
```

**风险与对策**

```text
· 训练标签是类别常量 → 模型学"高度→下探量"，对新物体是插值；可接受
· 若离线明显变差 → 说明这一维干扰了其他通道，回滚只需去掉 to_lerobot 那一行
· 需要开服务器（训练 2 小时）
```

### 第 2 步 · 按第 1 步结果决定（乙-B 有效则进评测）

```text
高度修好后能抓住 → 泛化第一版成立，去做 3 物体 × 6 集评测
仍然抓不住       → 走乙（几何通道）或丙（教 20 集）
```

乙的前置：补双视角数据（每集 20 秒，165→400 集约 3 小时）

```bash
./scripts/collect_ext.sh <物体名> 20      # 采集时默认 --save-ext，会存 D435i 帧
```

### 第 3 步 · 换机器后的冒烟（在 Windows 备份机上传后做）

```bash
# 新机器上：解包 → 起服务 → 真机 1 集
tar xzf sla_code.tar.gz -C /root && tar xzf sla_data.tar.gz -C /root/autodl-tmp/sla
./scripts/serve_ours4.sh ours6/24999
FIX=none ./scripts/validate_round.sh red_block_30mm 1
```

---

## 五、工具清单

| 脚本 | 用途 | 关键参数 |
|---|---|---|
| `scene_bg.py` | 背景差分认物体（免颜色，σ 1.1 mm） | `--capture` 拍背景；`--objects` 查物体；`--tier` 打印相机 x/z |
| `align_probe.py` | 测指尖与物体偏差 | `--save`；输出「指尖到物体最近处」才是判据 |
| `measure_height.py` | 免颜色测物体高度 | `--fg`；`--calibrate --known-mm 40` |
| `calibrate_tip_height.py` | 指尖离桌面标定（一次性，需胶带） | `--auto` → `--fit` → `--predict` |
| `tip_height.py` | 关节 → 指尖离桌面（h=0.88z+16.8） | `--here`；`--object-height` |
| `where_am_i.py` | 摆位提示（左右已修） | `--target u,v` |
| `run_v2.py` | 执行/采集/诊断 | `--start-shift`、`--tip-height-log`、`--auto-lift-answer`、`--empty-id1 628` |
| `servo_align.py` | D435i 对准原型（**贴物不可用**） | `--dry-run` |

---

## 六、云端打包（已完成，可关机）

`/root/autodl-tmp/pack/`：`sla_code.tar.gz`(4.7M)、`sla_dg_code.tar.gz`(12K)、
`sla_data.tar.gz`(603M)、`sla_ckpt_ours6_params.tar`(6.0G)、`sla_ckpt_ours6_trainstate.tar`(3.0G)、
`SHA256SUMS`、`RESTORE.md`、`pip-freeze.txt`

已下载到 Windows：`D:\_tina\tmp\sla-pack\`

```powershell
# 补拉（如果还有没下的）
New-Item -ItemType Directory -Force D:\_tina\tmp\sla-pack | Out-Null
scp -P 14354 root@connect.bjb2.seetacloud.com:/root/autodl-tmp/pack/sla_ckpt_ours6_params.tar D:\_tina\tmp\sla-pack\

# 传到新机器
$SRC = "D:\_tina\tmp\sla-pack"
scp -P <新端口> $SRC\sla_code.tar.gz $SRC\sla_data.tar.gz $SRC\sla_ckpt_ours6_params.tar $SRC\SHA256SUMS $SRC\RESTORE.md root@<新host>:/root/autodl-tmp/pack/
```

恢复与环境重建见包内 `RESTORE.md`（`uv venv` + `uv sync`，按 `pyproject.toml`）。

---

## 七、变更日志（只追加，最近在上）

| 日期 | 变更 |
|---|---|
| 2026-11-23 22:30 | 文档重构为七节；补入 11–18 条结论（长条指标修正、横向不差、ID2 会跟、高度被宽度误导、空夹/阈值修复）；下一步聚焦「按实测物体高度限下探」 |
| 2026-11-23 22:10 | 云端打包 9.1 GB，含校验与恢复说明；Windows 路径 `D:\_tina\tmp\sla-pack\` |
| 2026-11-23 13:40 | 极端测试：物体 u=170 时 ID2 +150 pulse 跟过去，但 ID5 压到 239（指尖 z 8–13 mm） |
| 2026-11-23 05:40 | 5 次重复性：间隙 5.8–12.5 mm，横向非瓶颈 |
| 2026-11-23 05:20 | 长条物体指标修正（到中心 → 到最近处），首次确认抓取成功 |
| 2026-11-22 11:45 | 固定偏移实验推翻"系统性 42 mm" |
| 2026-11-22 10:30 | 背景差分落地（2.3 px）；贴物伺服被遮挡卡死 |
| 2026-11-22 08:45 | 甲批次 6/6、步数 6.0（混合修复确认） |

---

## 八、7 维 state（物体高度）结果（2026-11-24）

### 做了什么

```text
① data/object_heights.json   16 个物体高度（兜底 30 mm）
② to_lerobot.py              state 6→7 维（第 7 维 = 高度 mm/100），action 仍 6 维
③ run_v2.py                  开局自动测高度（D435i）拼进 joint_state；--object-height-mm 可覆盖
④ 数据集 ours_lerobot7：577 集 / 8597 帧（7 维）
⑤ 训练 ours9：ours6/24999 → 30000（5000 步，1.2 s/it，显存 30.1 GB）
⑥ 新物体评测集 data/eval_newobj：5 集（含 4 次成功抓取）
```

### 离线结果

**51 集干净集**

| 模型 | per-step ID4 | ID5 | ID1 | net ID4 | net ID5 |
|---|---|---|---|---|---|
| ours6（6 维） | 11.6 | 13.2 | 10.7 | 38 | 62 |
| **ours9（7 维）** | **10.7** | 14.1 | 11.2 | **32.9** | 76.8 |

**未采物体 5 集（新）**

| 模型 | per-step ID4 | ID5 | ID1 | net ID4 | net ID5 |
|---|---|---|---|---|---|
| ours6 | 14.2 | 10.9 | 7.7 | 69.5 | 68.5 |
| **ours9** | **11.0** | 13.1 | 8.1 | **32.3** | 118.2 |

### 读法

```text
✅ ID4（伸臂/深度）明显变好：净误差 69.5 → 32.3（未采集）、38 → 32.9（51 集）
❌ ID5（进给/高度）变差：13.1 vs 10.9（未采集）、14.1 vs 13.2（51 集）
```

**注意**：离线 ID5 变差，不等于真机压桌变少——ID5 的净误差是开环累计，真实闭环里
每步都会重新观测。必须上真机看「闭爪时指尖 z」才知道 7 维有没有解决"压桌"。

### 服务状态

```text
服务：ours9/29999（GPU 24.6 GB，端口 18000 / 隧道通）
机械臂：未开机（step 通道 server_not_ready）
```

下一步（需要机械臂开机）：3 集未采物体，记录闭爪时 ID5 与指尖 z。

### 7 维 state 的真机初测（2026-11-24 07:40，ours9/29999）

```bash
--object-height-mm 12   # 手工给高度（背景照片是昨天的，自动测量不可信）
```

| 集 | 闭爪 ID5 | 闭爪 ID4 | 闭爪 ID1 | 抬升 ΔID1 |
|---|---|---|---|---|
| 1 | **237** | 550 | 597 | 0 |
| 2 | 293 | 629 | 600 | 0 |
| 3 | 281 | 614 | 591 | 0 |

**读法**

```text
· 下探深度没变：ID5 仍是 237–293（ours6 时期是 239–315）
  → 第 7 维"物体高度"没有阻止它继续往下压
· 但三次都闭在 591–600（软管的夹住区间 590–620），抬升没有滑落
  → 三次都可能夹住了（需人工确认）
```

**结论（初步）**：把高度当 state 喂进去，模型并没有据此调整下探量。
可能原因：训练里这一维是类别常量（软管类不在训练集，靠插值），模型没学到"高度→停深"的映射。

下一步：A/B（切回 ours6 跑同样 3 集），确认下探深度是否本来就一样。

---

## 九、SLA 空间对齐：终于真的开起来了（2026-11-24 晚）

### 四个坑（都踩过）

```text
坑 1  对齐训练入口不是 scripts/train.py，而是 scripts/train_align.py
      train.py 完全不读 align_enabled → 日志里 loss 没有 align 项，白跑
坑 2  不能从无对齐的 ckpt 续训：新模型多 align_projector → orbax 参数树不匹配
      → 只能从 SLA_base 全新训
坑 3  OmniVGGT 权重（4.87 GB）不在 haofuly/SLA_base，在 HF Livioni/OmniVGGT
坑 4  OmniVGGT 构造时要 dinov2 骨干；代码先找仓库内相对路径
      checkpoints/dinov2/dinov2_vitl14_reg4_pretrain.pth
      → 放一个空 dict 即可（后续 OmniVGGT.safetensors 覆盖全部骨干参数，
        cls_token 逐位一致已验证），省掉 1.13 GB 慢速下载
```

### 正在跑的训练（align10k）

```text
从 SLA_base 全新训 10k 步，batch 4，对齐系数 0.5，vla_layers_align 12
速度 0.91 s/step（1.1 it/s），显存 22 GB（不带对齐 batch 8 要 30.1 GB）
align_loss 0.0314（step200）→ 0.0184（step1400），action_loss 0.0124
日志 /root/autodl-tmp/sla/logs/train_align10k.log
ETA 01:30 左右
```

### 自动化（无需人守）

```text
/root/autodl-tmp/sla/auto_eval_align.sh
  轮询到 Step 9999 → 停服务 → 离线评测 51 集 + 新物体 5 集
  → 写 /root/autodl-tmp/sla/logs/auto_align_result.md
  → 服务切回 ours6（align10k 未真机验证，不当生产）
```

### 口径说明

```text
align10k = 基座 10k 步 + 对齐；ours6 = 基座 25k 步 + 无对齐
步数不同 → 只看趋势，不能直接判优劣
严格 A/B 还需一条 10k 步、不开对齐的基线（暂无）
```

### align10k 结果（2026-11-25 06:20）

跑完 10k 步（0.91 s/step，2h32m，align_loss 0.0314→0.0093）。

```text
评测集 51 集（干净集，--all）
              per-step                net
              ID4   ID5   ID1        ID4   ID5
align10k     14.5  15.3  20.2        58.5  64.5   ← 基座 + 10k 步 + 对齐
ours6        11.6  13.2  10.7        38    62     ← 基座 + 25k 步，无对齐（生产）
```

新物体 5 集：align10k per-step ID4 17.4 / ID5 14.4（ours6 14.2 / 10.9）。

**结论：10k 步的对齐模型全面不如 25k 步的 ours6，但步数不同，不能判优
劣。** 严格 A/B 需要步数对齐：要么把 align 续到 25k（再 3.8 h），要么训
一条 10k 步不开对齐的基线（3.4 h）。

### 两个评测脚本的坑（重要）

```text
/root/sla/eval_ours.py                    → 只评 23 集，且 eval_newobj 报 KeyError start_u
/root/autodl-tmp/sla/dg/eval_ours.py      → 正确：--all 评 51 集，含新物体集
以后一律用后者，别用前者。
```

### 自动化脚本的 bug（已修）

```text
auto_eval_align.sh 原来 grep "Step 9999"，但训练日志每 100 步才打一行，
永远匹配不到 → 训练其实 06:13 就跑完了，脚本还在干等。
改成检测 checkpoint 目录 align10k/9999 存在。
```

### align 25k 结果（2026-11-25 12:30）→ 对齐在本数据规模无收益

训练到 24999 的最后一次保存时**磁盘写满**（150G 用尽），报 RESOURCE_EXHAUSTED。
删掉 ours3/ours4/ours5 + align10k 旧档（留 20000/22500）腾出 47G，续训到 22500
后停止（用户要开机做真机）。

```text
                    per-step                net
                    ID4   ID5   ID1        ID4   ID5
align 22.5k        13.4  13.8  12.0       64.6  60.0   基座+22.5k+对齐
ours6 25k          11.6  13.2  10.7       38    62     基座+25k，无对齐（生产）

新物体 5 集
align 22.5k        16.0  14.6  —          80.2  97.2
ours6              14.2  10.9  —          69.5  68.5
```

判据（事先定）：per-step ID4 ≤ 10.5 且 net ID4 ≤ 34 → 未达标（13.4 / 64.6）。

**结论：SLA 空间对齐在 577 集这个数据规模上没有收益，ID4（深度方向）反而更差，
net ID4 恶化 +26.6；只有 net ID5 略好 2 pulse。对齐路线结案。**

原因推测：论文里对齐带来的增益来自 171 万集持续预训练；我们只在 577 集上
后训练 25k 步，教师信号没有足够的动作数据去"落地"成空间推理。

### 2026-11-25 关机交接（服务器 /root/autodl-tmp/HANDOVER_20261125.md）

```text
新补备份（pack/，共 1.03 GB）
  sla_code_delta_20261125.tar.gz        7.2K  websocket 补丁 + train.py + 空 dinov2 pth
  sla_logs_20261125.tar.gz              610K  90 个日志
  sla_eval_newobj_20261125.tar.gz       730K  新物体评测 5 集
  sla_lerobot_datasets_20261125.tar.gz  1.0G  ours_lerobot / ours_lerobot7
建议不备：align10k(18G，否决) / ours9(8.9G，否决) / OmniVGGT(4.6G，HF 可下)
          / SLA_base(12G，HF 可下) / venv(9.1G，pip-freeze 可重建)
可清理 32G：11-03 旧包 4.5G + caches 1G + align10k/ours9 27G
```

数据采集改为纯人工 → 深度路线停在第 0 步（代码已提交，数据 0 集）。

### 2026-11-28 夜间：ours11 / ours12 / ours13（新服务器 port 11678）

```text
数据 643 集 / 9939 转移（新增 66 集带 D435i 外视角 + 深度）
ours11 = ours6 + 5k，全量，深度槽=腕部图
ours12 = ours11 + 1.5k，只喂 66 集深度数据（槽=深度编码图）
ours13 = ours6  + 1.5k，同上（隔离"多数据"）
```

| 模型 | 51集 per-step ID4 | ID5 | ID1 | net ID4 | ID5 | 新物体 ID4 | ID5 |
|---|---|---|---|---|---|---|---|
| ours6 | 11.6 | 13.2 | 10.7 | 38 | 62 | 14.2 | 10.9 |
| ours11 | 11.1 | 11.9 | 11.4 | 44.4 | 48.6 | 13.8 | 11.0 |
| ours12 | 11.6 | 10.5 | 11.6 | 62.2 | 36.2 | 18.5 | 9.9 |
| ours13 | 14.3 | 11.7 | 17.4 | 83.7 | 38.4 | 22.7 | 12.7 |

**深度消融（20 集深度数据，只换第三个图像槽）**

```text
ours12  wrist 9.6 → depth 7.7（ID4 -20%）, ID1 12.6 → 9.6
ours13  wrist 11.2 → depth 8.2（ID4 -27%）, ID1 17.0 → 11.0
```

**结论：深度通道第一次拿到"模型真的在用"的硬证据**；但 ours12/13 在 51 集上变差，
因为那批评测集第 3 槽放的是腕部图（分布不同），只能当退化参考，真判据是真机。

```text
ours13 证明：只用 66 集会把动作侧带偏（ID1 误差 17.4）→ 深度训练必须两段式
报告：服务器 /root/autodl-tmp/sla/logs/NIGHT_REPORT.md
```
