# 进展跟踪（唯一活文档）

> 规则：**做到哪更新到哪**。做过的结论进第二节，没解决的进第三节，下次怎么做进第四节（每条带命令）。
> 更新于：2026-11-22 11:45

---

## 一、目标与判据

```text
最终目标   抓任意物体（没见过的形状 / 颜色 / 材质）
当前能力   6 种已采物体可用；未采物体横向误差 −42…+28 mm，方差未量化
成功判据   3 个未采物体、九宫格任意点，成功率 ≥ 2/3
```

边界（已排除，不再投入）：

```text
再训全参               ours7/ours8 两轮均无提升
再堆同物体数据          边际收益 ≈ 0
点云 / 手眼标定做主控    三次尝试均失败
5 集定版本              改 ≥6 集且同日完成
```

---

## 二、已做且有结论（可依赖）

| # | 结论 | 证据 | 状态 |
|---|---|---|---|
| 1 | **推理端混合有效** | BLEND=0 4/6 → BLEND=4 6/6；再验 6/6，步数 7.9→**6.0** | ✅ 生产默认 BLEND=4 |
| 2 | **混合票数上限曾是 bug** | `--blend` 只删过期键、没限票数；已改成只存前 N 行（`1ab8964`），带回归测试 | ✅ 已修 |
| 3 | **全参训练无收益** | ours7 过拟合（per-step ID4 11.2→20.5）；ours8 与 LoRA 打平（10.3 vs 11.6） | ❌ 不再做 |
| 4 | **闭爪高度不是问题** | 577 集示范闭爪 h 中位 **41.5 mm**；模型 38.8 / 46.3 mm 落在区间内 | ✅ 不用改 |
| 5 | **"模型闭爪偏高"是假的** | 当时拿"相机顶面 28 mm"比"FK 折算 h"，两个零点不同；同尺子比较一致 | ✅ 认知已纠正 |
| 6 | **深度测绝对高度不可用** | RANSAC 平面抖 18 mm；深度带中位 σ<1 mm 但随取样几何漂 **±4 mm** | ❌ 只当提示 |
| 7 | **背景差分认物体有效** | 物体中心 σ 29.9 px → **2.3 px（≈1.1 mm）**，提 27 倍 | ✅ 工具已落地 |
| 8 | **贴物闭环伺服不可行** | 手指遮挡：ID6+25 时指尖跳 185 px（u 387→572），探测增益 ≈0 | ❌ 放弃该形态 |
| 9 | **HOME 位大角度修正不可行** | 增益 ID6 −0.15 / ID2 −0.20 mm/pulse，修 42 mm 需 280 pulse | ❌ 放弃 |
| 10 | **"未采物体系统性偏 42 mm"被推翻** | 固定偏移实验：0→−41.6、+7→−19.3、+9→+27.4、+12→+28.0 mm；2 pulse 差 47 mm | ⚠️ 是方差不是偏差 |
| 11 | **摆位指示左右曾反了** | 按提示挪 5 cm，u 203→145，偏差变大 → 机械臂左侧 = u 减小；已改回并写进文件 | ✅ 已修 |
| 12 | **规划走位没有绕过限幅** | "单步 266 pulse"实为政策 B 连走 5 个航点，每个 `chunk=20` | ✅ 假警报 |

已修的真 bug（都带回归证据）：混合票数上限、摆位左右方向、`align_probe` 认错物体（先认机械臂、再认插排、蓝立方实为青色 H≈194°）、`--tip-height-log` 记在错误的时刻/用了过期的关节值。

---

## 三、未解决（下次要回答的）

```text
① 未采物体横向误差的方差有多大？   现在只有 n=1 数据，值在 −42…+28 mm 之间跳
② 误差是"位置"造成还是"物体"造成？  缺一个控制实验（同摆位、已采 vs 未采物体）
③ 新物体要不要走"教 20 集"？       取决于 ①② 的结论
```

---

## 四、下次开工（按顺序，每条带命令）

### 第 0 步 · 控制实验（10 分钟）：位置还是物体

```bash
cd /ws/tools/diffusion_grasp
# ① 已采物体，摆在 u≈320 v≈140（用 where_am_i 摆准）
python3 scripts/where_am_i.py --object red_block_30mm --target 320,140
FIX=none ./scripts/validate_round.sh red_block_30mm 2

# ② 同一摆位换成未采物体（不要标颜色，用 --skip-detect 纯图像跑）
python3 scripts/run_v2.py --policy remote --object any_new_object --skip-detect \
  --no-close-fix --no-path-fix --no-servo --steps 60 --chunk 2 --blend 4
#   屏幕出现「模型要闭爪」时按 q（别让它闭）
ROS_DOMAIN_ID=100 python3 scripts/align_probe.py --save /tmp/step0.jpg
```

判据：红木块也偏 → 摆位/系统问题；只有新物体偏 → 模型没认出新物体。

### 第 1 步 · 重复性（30 分钟）：量化方差

```bash
# 同一摆位、同一未采物体，重复 5 次（每次按 q 不闭爪，然后量）
for i in 1 2 3 4 5; do
  python3 scripts/run_v2.py --policy remote --object any_new_object --skip-detect \
    --no-close-fix --no-path-fix --no-servo --steps 60 --chunk 2 --blend 4
  ROS_DOMAIN_ID=100 python3 scripts/align_probe.py --save /tmp/rep_$i.jpg | tail -2
done
```

判据：

```text
σ < 10 mm   → 偏差可修（第 2 步走甲）
σ > 20 mm   → 方差主导（第 2 步走乙）
```

### 第 2 步 · 按 σ 分支

**甲（σ 小）：固定补偿**

```bash
# 用第 1 步 5 次的平均偏差算 pulse：低姿态增益约 3.2–5.8 mm/pulse
python3 scripts/run_v2.py --policy remote --object any_new_object --skip-detect \
  --no-close-fix --no-path-fix --no-servo --steps 60 --chunk 2 --blend 4 \
  --start-shift "6:+N"          # N 由平均偏差算出，正负按实测符号
```

**乙（σ 大）：转向容错，不修精度**

```bash
# 夹爪张开更大 + 下探更深，用容错换成功率（先 3 集试）
python3 scripts/run_v2.py --policy remote --object any_new_object --skip-detect \
  --no-close-fix --no-path-fix --no-servo --steps 60 --chunk 2 --blend 4 \
  --retry-id5 40 --close-retries 2
```

**丙（都失败）：教 20 集**（已知可靠，约 2 小时/物体）

```bash
./scripts/collect_ext.sh <新物体名> 20     # 先按 object_profiles 加颜色
python3 scripts/build_dataset.py          # 重建后必须重跑 backfill_uv / fit_close_toolpoint
# 训练 5k 步 + 9 点验证，见 docs/plan/real_eval_quickref.md
```

### 顺手做（与本轮结论无关，可随时）

把背景差分接进采集与验证，新物体就不用标 HSV：

```bash
# 清空桌面拍背景（每次挪动相机/换桌后重拍）
python3 scripts/scene_bg.py --capture
# 之后验证物体在不在
python3 scripts/scene_bg.py --objects --save /tmp/obj.jpg
```

---

## 五、工具清单（今天新增/改过）

| 脚本 | 用途 | 用法 |
|---|---|---|
| `scene_bg.py` | 背景差分认物体，**免颜色**，σ 1.1 mm | `--capture` 拍背景；`--objects` 查物体 |
| `align_probe.py` | 测夹爪与物体的横向偏差（D435i 同图） | `ROS_DOMAIN_ID=100 python3 scripts/align_probe.py --save /tmp/a.jpg`；应急 `--object-uv u,v` |
| `measure_height.py` | 免颜色测物体高度（σ<1 mm，系统偏差 ±4 mm） | `--fg --frames 5`；`--calibrate --known-mm 40` |
| `calibrate_tip_height.py` | 指尖离桌面标定（需胶带，一次性） | `--auto` → `--fit` → `--predict` |
| `tip_height.py` | 关节 → 指尖离桌面（FK 模型 h=0.88z+16.8） | `--here`；`--object-height` |
| `servo_align.py` | D435i 对准原型（**已验证贴物时不可用**，护栏齐全） | `--dry-run` 只对准 |
| `where_am_i.py` | 摆位指示（左右已修正） | `--object X --target u,v` |
| `run_v2.py --start-shift` | 起步固定偏移，做受控实验用 | `--start-shift "6:+7"` |
| `run_v2.py --auto-lift-answer` | 无人值守时回答"抓住了吗" | `--auto-lift-answer y` |

护栏现状（两次事故换来的）：`servo_align` 已改成相对位移 + 单步≤60 + ID5≥320 + 抬不动即停；`run_v2` 原有 ID5 地板、z-min、触桌中止不变。

---

## 六、变更日志（只追加，最近在上）

| 日期 | 变更 |
|---|---|
| 2026-11-22 11:45 | 本文档重构：按"结论 / 未解决 / 下次命令"组织；补全第 0–2 步的执行命令与判据 |
| 2026-11-22 11:15 | 固定偏移实验推翻"42 mm 系统性偏差"→ 是跑间方差；新增 `--start-shift` |
| 2026-11-22 10:30 | 背景差分落地（2.3 px）；贴物伺服被遮挡卡死，写清原因 |
| 2026-11-22 09:30 | R1 诊断：未采物体横向偏 42 mm（后来被推翻为方差）；`align_probe` 改免颜色 |
| 2026-11-22 08:45 | 甲批次 6/6、步数 6.0；P0-a 混合修复确认 |
| 2026-11-22 08:00 | 示范统计（577 集）推翻"闭爪偏高"；高度通道改为只做诊断 |
| 2026-11-22 早 | 摆位左右方向修正；`--tip-height-log` 接入 `validate_round.sh` |

---

## 七、重要修正：长条物体的误差指标错了（2026-11-23 05:20）

`align_probe.py` 原来用"夹爪尖到物体**中心**"算横向偏差。对细长物体（粉色软管 12 cm）
这个指标会把"夹在端头"报成"偏 63 mm"，而实际两指正夹住管口。

已改成两个更贴合的指标：

```text
指尖到物体最近像素的距离（mm）
指尖是否落在物体掩码内部
判据：指尖在物体上 或 最近距离 ≤ 25 mm
```

### 由此得到的一次成功

```text
05:05 那集（未采物体 = 粉色软管）
模型自己走到闭爪位，测：指尖到物体最近 16.8 mm（判对准）
闭爪 → ID1 602（细管本来就只能到 600 左右）
抬升 ID5 +152 → 软管从桌面消失
⇒ 对准 + 闭爪 = 抓起来了
```

**结论修正**：模型对未采物体并非"必然偏 42 mm"，而是**跑间方差大**——
这次落在 17 mm 内就抓住了。之前"42 mm"里有一部分是中心距指标造成的虚高。

### 下次的第 1 步（重复性）要改用新指标

```bash
ROS_DOMAIN_ID=100 python3 scripts/align_probe.py --save /tmp/rep_$i.jpg
# 看输出里的"指尖到物体最近处"，不看"中心距"
```

---

## 八、重复性实验（2026-11-23 05:40，未采物体 = 粉色软管，n=5）

每轮：模型自己走到闭爪位 → 停 → 用新指标测间隙 → 闭爪 → 抬升 150 → 放回 → 3 秒人工摆正。

| 轮次 | 指尖到物体最近处 | 闭爪 ID1 | 抬升后 ID1 增量 |
|---|---|---|---|
| 1 | 6.1 mm | 557 | 0 |
| 2 | 8.6 mm | 617 | +7 |
| 3 | 12.1 mm | 602 | +3 |
| 4 | 5.8 mm | 574 | +7 |
| 5 | 12.5 mm | 574 | 0 |

```text
间隙：中位 8.6 mm，σ 3.0，范围 5.8–12.5  → 5/5 都在 25 mm 判据内
```

**结论：未采物体的横向放置其实是好的（≤12.5 mm）。此前"42 mm"是中心距指标造成的虚高。**

新的问题回到"闭爪后是否真的夹住"：ID1 在 557–617 之间波动，
细管（约 12 mm 厚）正常应在 590–610。557 偏高（夹得偏松/夹到端头），617 偏低（可能空夹或滑）。

下一步该量的是**闭爪后的保持能力**，不是横向对准：
```text
· 每个 ID1 值对应"抬升后是否滑落"（ID1 增量 > 5 视为滑）
· 需要 ≥10 次才看得出 ID1 与成功的分界
```

---

## 九、遗留事项（记下来，以后做）

### 为什么模型表现得像"记位置"

行为克隆学的是 p(动作 | 图像)。未采物体的图像特征无法驱动动作，模型退回示范里的平均落点。
今天 16 集统计：起点 u 变 36 px、v 变 90 px，闭爪姿态几乎不变（ID2 只差 4 pulse）→ 落点固定。

**关键事实（2026-11-12 已核查）**：ours1–ours6 全部 `use_alignment=False`，
`checkpoints/component/omnivggt` 也不存在 —— **现在跑的是 π0.5 + LoRA，SLA 的空间对齐从未启用**。
所以"没有几何先验"是结构性的，不是数据不够。

### 两条候选修法（待办，尚未评估）

| 选项 | 做法 | 成本 | 风险 |
|---|---|---|---|
| **甲** | 真正启用 SLA 对齐（OmniVGGT 教师，`use_alignment=True`） | 需 OmniVGGT 权重 + 显存；5090 32G 勉强，可能要降 batch | 权重是否可得未核实；训练/推理都要改 |
| **乙** | 手工喂几何：把背景差分的物体掩码（或深度图）作为额外输入通道 | ~1 天（数据侧加通道 + 训练一次 5k 步） | 输入分布变了，旧数据要重跑；但能直接告诉模型"物体在这" |

先做哪个等实测：如果甲/乙都难，就继续"教 20 集"的路线。

### 当前实验状态（2026-11-23 13:40）

```text
正在做：验证"记位置 vs 感知"——沿横向摆三档（A 中心 / B 左 / C 右），
        每档跑到闭爪位停下，用 align_probe 量"指尖相对物体"的偏移
判据：三档偏移接近（<15 mm）= 感知；偏移随物体移动（≈50 mm）= 记忆
```

摆位判定命令（已加档位输出）：

```bash
python3 scripts/scene_bg.py --objects --tier
# >>> 当前档位：C（机械臂右侧）   （相机横向 x +70 mm，目标 A=±30 / B≤-40 / C≥+40）
```

同时修掉一个测量噪音：背景差分原来会抓到 0.87 m 处背景（左边缘 400 px 的杂物），
现在默认只看 0.5 m 以内（`--z-max`）。

---

## 十、乙：把几何喂进模型（设计，待实施）

### 为什么选这条

```text
证据：模型横向会跟（ID2 一次 +150 pulse 跟到 u=170 的物体）
      但高度被 w（腕部图里的物体宽度像素）误导：
      细物体（软管 12 mm）在图像里天生"细" → 被读成"远" → 一路下压到 z 8–13 mm
结论：缺的不是"看哪里"，而是"物体有多大/多高"这个标量
```

`--id5-floor` 这类硬编码被否决（用户采集时 ID5 本来就常低于 300）。

### 方案

```text
输入侧：给模型多一个通道 —— 物体掩码（背景差分得到，免颜色）
  做法 A1：把掩码画成第二张图（三通道复制），走 cam_high 之外的第 4 个槽
  做法 A2：把掩码叠加到 cam_high 上（红边），不改输入槽数量
  做法 A3：把"物体顶面高度 mm"作为一个标量拼进 state（最省事）

我倾向 A3 + A2 组合：
  · A3 直接把缺失的那个标量给模型（高度），训练量最小
  · A2 不改架构，只改像素，风险最低
```

### 工作量

```text
数据侧 0.5 天：给 577 集重算掩码/高度（背景差分要每集重放一遍 D435i 帧）
训练侧 0.5 天：A3 改 state 维度（π0.5 的 state 是 6 维，加 1 维要改 config）
验证   0.5 天：5000 步 + 51 集离线 + 真机 3 集
```

### 前置条件

```text
· 需要云端 GPU（本次训练要开机）
· 需要 577 集的 D435i 帧可回放（data/episodes 里 ext 帧只存了 165/577 集！
  → 只有双视角那部分能算掩码；其余要用腕部图，做不到背景差分）
```

**这条前置是个硬伤**：只有 165/577 集有外部视角帧。若只在那 165 集上训练新通道，
数据量比现在小 3.5 倍，可能反而变差。

替代：让模型直接学"从腕部图估物体高度"（回归头），
或者先补采双视角数据（每集 20 秒，165→400 集约 3 小时）。

---

## 十一、云端打包与迁移（2026-11-23 22:10）

服务器上已生成 `/root/autodl-tmp/pack/`：

| 文件 | 大小 | 内容 |
|---|---|---|
| `sla_code.tar.gz` | 4.7 MB | SLA 仓库（含 pyproject.toml） |
| `sla_dg_code.tar.gz` | 12 KB | 训练/评测脚本（dg，不含数据） |
| `sla_data.tar.gz` | 603 MB | 训练集 577 集 + 评测集 51 集 |
| `sla_ckpt_ours6_params.tar` | 6.0 GB | ours6/24999 的 params（推理/部署用） |
| `sla_ckpt_ours6_trainstate.tar` | 3.0 GB | ours6/24999 的 train_state（续训用，可不要） |
| `SHA256SUMS` / `RESTORE.md` / `pip-freeze.txt` | 小 | 校验、恢复说明、版本 |

### 拉到本机（备份机是 **Windows**，放 `D:\_tina\tmp\sla-pack\`）

PowerShell 里跑（Windows 自带 OpenSSH 与 tar.exe）：

```powershell
# 先建子目录，所有包都放这里
New-Item -ItemType Directory -Force D:\_tina\tmp\sla-pack | Out-Null
$DST = "D:\_tina\tmp\sla-pack"

# ① 小文件 + 数据（tar 流，比逐个 scp 快）
ssh -p 14354 root@connect.bjb2.seetacloud.com "cd /root/autodl-tmp/pack && tar cf - sla_code.tar.gz sla_dg_code.tar.gz sla_data.tar.gz SHA256SUMS RESTORE.md pip-freeze.txt" | tar xf - -C $DST

# ② 6 GB 的 params
scp -P 14354 root@connect.bjb2.seetacloud.com:/root/autodl-tmp/pack/sla_ckpt_ours6_params.tar $DST\

# ③ 需要续训再加 3 GB 的 train_state
scp -P 14354 root@connect.bjb2.seetacloud.com:/root/autodl-tmp/pack/sla_ckpt_ours6_trainstate.tar $DST\
```

校验（PowerShell）：

```powershell
cd D:\_tina\tmp\sla-pack
Get-FileHash sla_code.tar.gz,sla_data.tar.gz,sla_ckpt_ours6_params.tar -Algorithm SHA256 | Format-Table Hash,Path
# 与 SHA256SUMS 对照
```

> scp 不支持断点续传；如果 6 GB 中途断了，装个 rsync（或走 WSL）更稳：
> `rsync -avP -e "ssh -p 14354" root@...:/root/autodl-tmp/pack/ /mnt/d/_tina/tmp/`

### 上传到新机器

```powershell
# PowerShell（Windows 备份机）
$SRC = "D:\_tina\tmp\sla-pack"
ssh -p <新端口> root@<新host> "mkdir -p /root/autodl-tmp/pack"
scp -P <新端口> $SRC\sla_code.tar.gz $SRC\sla_dg_code.tar.gz $SRC\sla_data.tar.gz $SRC\sla_ckpt_ours6_params.tar $SRC\SHA256SUMS $SRC\RESTORE.md root@<新host>:/root/autodl-tmp/pack/
```

Linux 机器上则用 rsync：

```bash
rsync -avP /path/to/sla-pack/ root@<新host>:/root/autodl-tmp/pack/ -e "ssh -p <新端口>"
```

### 不落地直传（服务器到服务器）

```bash
ssh -p 14354 root@connect.bjb2.seetacloud.com \
  'cd /root/autodl-tmp/pack && tar cf - sla_code.tar.gz sla_data.tar.gz sla_ckpt_ours6_params.tar' \
  | ssh -p <新端口> root@<新host> 'tar xf - -C /root/autodl-tmp/pack'
```

**注意**：`env_diffusion.tar.gz`、`hf_models.tar.gz`、`workspace.tar.gz` 是 11-03 的旧包，与本次无关。
