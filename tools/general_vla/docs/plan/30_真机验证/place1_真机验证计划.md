# place1 真机验证计划：先闭环、再单次、再 10 次固定位

- 日期：2026-12-18
- 状态：**阶段 0–2 已完成（本地模型/服务、run_place、离线回放与 dry-run 逻辑测试）；待人工真机预检/试跑；未操作机械臂**
- 检查点：云 27346 的 `/root/autodl-tmp/sla/place1/ckpt/2000/params`（2000 步，离线最佳）；已合并到本机 `/home/dir/models/place1_2000/params`（5.9G，含 assets/recipe）
- 配套：`docs/plan/20_训练与评测/place_side首轮试训决策.md`、`docs/plan/40_多样任务采集/任务定义与协议.md`

本阶段只验证：**给定红块和绿块，模型能否自主完成抓红块→搬运→松爪→落在绿块左侧**。不把语言泛化、换物体或人手交接混进第一轮。

---

## 0. 先确认现有链路不能直接跑

已核对本地代码：

- `tools/diffusion_grasp/scripts/run_v2.py` 在 `outcome == 'close'` 时 `break`，之后由脚本执行 `lift_fast` / `place_back_and_home` / 张爪；`--no-place-back` 也不会让策略继续搬运和松爪。**不能用它直接评测 place_side。**
- `run_v2.py` 的远程观测默认 `--ext-policy wrist`、`--depth-slot wrist`；但 place1 训练使用三路不同输入：`cam_high`=D435i 外视、`cam_left_wrist`=腕部 RGB、`cam_right_wrist`=深度编码 RGB。实机必须显式保证三路正确，不能沿用旧默认。
- 训练导出是 **6 维 state/action** `[ID2,ID3,ID4,ID5,ID6,ID1]`（pulses/1000；前 5 轴相对、ID1 夹爪绝对）。旧抓取脚本传 7 维（多一维物体高度），目前被 `SingleArmInputs` 截到前 6 维，但 place1 新链路应显式只构造 6 维，避免归一化/轴顺序歧义。
- 旧 `run_v2` 的 `close_and_probe`、`close_fix`、`servo`、`path_fix`、空夹重试和 `place_back_and_home` 是为旧抓取任务写的，会覆盖或打断 place1 的策略动作；place1 必须另开执行路径，不能只在旧脚本上关几个开关。

---

## 1. 部署与模型准备（不碰机械臂）

### 1.1 把 2000 步检查点放到 230 本机

目标不是每次通过跨境网络调云端：真机推理放在 **230 的 5070 Ti**，避免跨境抖动和避免占用共用云实例。

1. 从云 27346 拉：
   - `/root/autodl-tmp/sla/place1/ckpt/2000/params`（约 6.3 GiB）
   - `/root/autodl-tmp/sla/place1/ckpt/2000/assets/place1/norm_stats.json`
   到 `/home/dir/models/place1_2000/`，传完做尺寸与 sha256 校验，使用断点续传。
2. 在本地 SLA 配置中新增 place1 服务配置（不改旧 ours20a 配置）：
   - `Pi0Config(pi05=True, paligemma_variant='gemma_2b_lora', action_expert_variant='gemma_300m_lora')`
   - `Horizon=50`、`state_dim=6`、`use_quantile_norm=True`、`asset_id='place1'`
   - 资源目录指向本机 `place1_2000/assets/place1/`
3. 在 230 起本地 JAX policy websocket 服务（新端口，例如 `:18001`，不杀旧的 ours20a 服务），确认：
   - 加载完整 params 成功，显存预算在 16.6 GB 内（模型推断约 7 GiB 量级）
   - 用保存的 `place1` 验证帧发一次推理，结果与离线 `eval_500/1000/2000` 的同口径首步结果一致
   - 推理稳态延迟、显存和显存余量记录到日志

### 1.2 推理前必须固定死的输入约定

| 项目 | 固定值 |
|---|---|
| prompt | `put the red block on the left side of the green block` |
| 相机 | 外视 `cam_high` + 腕部 `cam_left_wrist` + 深度编码 `cam_right_wrist` |
| state | 6 维 `[ID2,ID3,ID4,ID5,ID6,ID1]`，pulses/1000 |
| 动作输出 | 模型输出 50×6 绝对目标位形，前 5 轴转增量，ID1 绝对目标；执行器和归一化统计用 **place1** 而非 `ours` |
| 外参 | 外部 D435i 只用于图像校验；机械臂 base 是唯一稳定参考系；不在测试中挪动外相机 |

---

## 2. 先做放置专用执行器（`run_place.py` 或 `run_v2 --task place_side`）

不改旧抓取主线，新增一个薄执行器，复用 `run_v2` 的 `StepChannel`、动作护栏、图像读取和日志骨架：

1. **推理**：每步取当前三路图像 + 6 维 state，发送固定 prompt；按需 `--chunk 1/2` 执行后用新观测重规划。首轮保守用 `chunk=1`（先实测延迟和稳定性，再决定是否 `chunk=2`）。
2. **动作语义**：保留模型的绝对目标→增量转换；ID2–ID6 受现有 `ENVELOPE`/单步 delta 限制，ID1 受 `ID1_RANGE` 和输入校验；禁止旧脚本的 `close_and_probe`/`close_fix`/`servo`/`path_fix`/空夹重试/`place_back_and_home` 接管。
3. **阶段终止**：从实际状态记录阶段，不用脚本替模型下结论：
   - close：ID1 连续上升并保持夹持（参考标注：夹持值 ≥450 且后续保持；且物体伴随抬升）
   - transport：闭爪后机械臂位姿相对闭爪点移动 ≥15 mm
   - release：从夹持峰值下降 ≥30 pulse 且连续两步保持（与 `annotate_task_episodes.py` 同口径）
   - release 后只允许短退离/停止；检测到再次闭爪、总线静默、超时或异常立即停，不自动回 HOME
4. **安全护栏**：保留六道护栏（舵机包络、单步 delta、ID5 地板、FK 指尖 z ≥12 mm / 桌面守卫、限速、门停止），并保留人工急停/Ctrl-C。首轮全程手动逐步确认更安全；确认后才有自动模式。
5. **记录**：每次推理保存三路帧、state、原始预测 50 步、实际执行动作、阶段判定、时间戳、推理耗时、当前 checkpoint/prompt/相机配置；目录独立于训练集，例如 `data/place_eval/<timestamp>/`。绝不混入 `data/episodes` 或训练集。

### 2.1 先离线回放，不上真机

- 用已保存的 5 集 place 验证帧逐帧跑本地服务，和离线 evaluator 对比首步 6 维动作，确认 API 输入顺序、归一化、相机槽位完全对齐。
- 用一条验证集轨迹回放整段预测，确认预测序列能出现 `close`、`transport`、`release`，而不是一直开爪或停在抓取。
- 用当前真实场景拍一帧（不动臂）做 **dry-run**：检查三路图非黑、state 在训练范围、输出非全零、预测中 ID1 先升后降、ID5 不压桌；保存预测序列供人工看。

**这一节全部通过后，才允许做第一次真机动作。**

---

## 3. 真机前置与安全流程

用户在场操作，助手只准备脚本/读日志；不自动挪物体凑成功率。

1. 确认没有采集/其他推理进程在跑，230 GPU 空闲，机械臂电源和急停可用。
2. 只读检查：`bash tools/general_vla/src/command/23_collect_preflight.sh --force-ros` 之前先用 `--no-home`（不自动动臂）；确认 Pi、ROS、腕部出图、D435i 外视、step 通道、servo guard 可读。
3. 确认 HOME、夹爪张开（ID1≈300）；地面/桌面无遮挡；D435i 固定位置在本次测试中不再移动。
4. 启动本地 place1 policy 服务，确认端口、checkpoint 路径、prompt、三路相机槽位；记录 `served_model`。
5. 手工摆第一次试跑的红/绿块（按测试卡），操作员确认起点 A 在 B 右侧且尚未达到目标；按 `Ctrl-C` 只会中止当前步，不自动继续动臂；失败/中断后先人工确认，再决定归位。

---

## 4. 试跑 1 次（不计入 10 次正式样本）

- 目的：验证执行器、相机槽位、动作语义、终止判定和急停链路，不用于估计成功率。
- 先用逐步确认模式（每步 Enter 放行），观察：
  - 抓的是红块不是绿块
  - 闭爪后是否继续抬升/搬运，而非停在抓取终点
  - 搬运目标是否随绿块位置变化
  - 是否由模型自己发出松爪，而非脚本 `place_back`
  - 放稳后是否停止、是否碰动绿块
- 若出现以下任一情况，**停止，不进入 10 次**：选错物体、夹空后继续下压、指压桌、搬运中掉落、脚本代做松爪/放置、急停触发、总线静默、预测全零或异常跳变。
- 试跑结束后人工将机械臂通过安全命令回到 HOME（张爪），抓 HOME 腕图做一次坐标测量验证；不把试跑数据加入训练/正式分母。

---

## 5. 正式 10 次固定摆位

### 5.1 测试卡先冻结

- 设计 **5 对 = 10 次**：每对固定红块 A 起点，只把绿块 B 移到两个位置；两个 B 对应的目标落点带不能重叠。
- 先在现有可达九宫格中选出 5 对组合并写成测试卡：
  - B 在两个位置上时，A 起点都要在 B 的右侧（A 尚未在左侧）；
  - 每个 B 对应的 A 目标区域（`y_A ∈ [y_B+60, y_B+80]`、前后对齐）都可达；
  - 两目标区域不重叠，最好用右列/中列等 **y 相差 ≥100 mm** 的 B 格位；
  - 10 次合计覆盖近/中/远 B 约 **3/4/3**。
- 测试卡写入文件后才开跑；跑完按顺序记录，不因失败改摆位、不重试凑成功。

### 5.2 每集运行

1. 按测试卡摆 A/B；拍照记录初始图；人工/程序确认 A 不在 B 左侧。
2. 执行 `run_place`（第一轮建议 `chunk=1`、步数上限 60–80、逐步或半自动确认；若已通过试跑和若干次自动步，再考虑自动执行整条）。
3. 记录：选错物体/夹空/掉落/提前松爪/未搬运/碰动 B/超时/总线异常等失败原因；不覆盖、不删除失败记录。
4. 松爪后停止；操作员确认安全，张爪回 HOME，再拍 HOME 腕图测量最终坐标。

### 5.3 成功判据（与决策文档一致，先写死）

严格成功必须全部满足：

- 抓起的是红块，搬起并搬到绿块左侧，由策略自主松爪；
- 松爪后红块稳在桌面，未掉落、未压绿块；
- 最终静止位置在机器人 base 坐标系：
  - `60 ≤ y红 − y绿 ≤ 80 mm`
  - `|x红 − x绿| ≤ 60 mm`
- 绿块未被推离原位（建议同时记录位移；正式判据冻结前明确「未碰动」的测量容差）；
- 无人工代做动作、无急停/异常中止。

坐标测量首选：回 HOME 后的腕部图像 + `grid_map.locate_wrist`（红/绿颜色块）映射到机器人 base；外部 D435i 图像只做人工交叉检查，不把外相机坐标当左右依据。测量失败记 `pos_unknown`，不自动算成功；另列「只在左侧但不满足 60–80/对齐」的松口径结果。

### 5.4 汇总裁决

| 严格成功 /10 | 下一步 |
|---|---|
| ≥8 | 同权重进入反向零样本（红绿角色交换、换 prompt，不采数据不训练） |
| 5–7 | 按失败阶段分类：定位/抓取错误查数据与执行器；搬运/落点错误补该状态纠正；不要盲目补同类集 |
| <5 | 先排查模型输入槽位、归一化、动作语义、执行器和训练配比；暂停真机扩大测试 |

**正任务成功不等于听懂语言**：还需同一摆场、只改 prompt（如红/绿角色交换、绿→红）且两种目标都未满足的对照。反向任务另行 10 次，先不混入训练。

---

## 6. 执行顺序（gate 图）

```text
[0] 2000 步 full params + norm_stats 拉到 230
      ↓ 校验 restore + 离线首帧对齐
[1] 实现 run_place + 三路相机 + 6D state + 阶段/停止/安全
      ↓ 离线回放 + 真机画面 dry-run + 安全预检
[2] 试跑 1 次（人工逐步，安全/阶段通过）
      ↓
[3] 10 次固定 5 对测试（记录严格成功/失败原因）
      ↓
[4] ≥8/10：反向零样本 10 次；否则按失败阶段修复
      ↓
[5] 同场换指令 + 换参照的泛化对照，再决定下一轮采集/基座
```

当前只完成到「规划与训练检查点」；第 0 步模型拷贝/本地服务、第 1 步 execute 脚本、第 2–5 步真机测试均尚未执行。

---

## 7. 已完成准备（2026-12-18 22:05）

- **本地模型**：云 2000 步 full params 通过 699M bf16 可训练权重合并到本地 `ours20a` 冻结底，保存 `/home/dir/models/place1_2000/params`；assets/place1 norm_stats 与 recipe 已放同目录。
- **本地服务**：`bash tools/general_vla/src/command/28_serve_place1.sh 18001` 已启动并监听 `:18001`（`train_ours_place`，JAX，GPU 约 13.5 GiB）；不依赖云实例/隧道。
- **执行器**：`tools/general_vla/src/place1/run_place.py`，3 路独立相机（外视、腕部、深度编码；深度缩到训练时的 640×400）、6 维 state、固定 prompt、模型动作直驱；无旧 close_probe/close_fix/servo/place_back；release 停止；默认需 `--run` 才允许动臂，`--dry-run` 不动。
- **离线回放**：`replay_place.py` 在本地 `:18001` 跑 5 集 val 全部帧（stride=2），首步 MAE 12.65 / 13.17 / 12.41 / 13.97 / 13.98 pulse，与云 2000 回放（~12.7–14.0）一致；`run_place` 阶段/护栏用 fake channel 单测通过。
- **未做**：尚未运行实测画面 dry-run、尚未动机械臂、尚未做试跑/正式 10 次。

### 给人工的命令（先只读 dry-run，不动臂）

```bash
cd /home/dir/ws
tools/general_vla/src/command/23_collect_preflight.sh --no-home
python3 tools/general_vla/src/place1/run_place.py --server 127.0.0.1:18001 --dry-run --no-home --steps 1
```

dry-run 通过后再逐步试跑（每步 Enter 确认）：

```bash
python3 tools/general_vla/src/place1/run_place.py --server 127.0.0.1:18001 --run --no-home --steps 60
```
