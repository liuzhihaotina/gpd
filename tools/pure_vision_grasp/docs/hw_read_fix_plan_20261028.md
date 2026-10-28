# 硬件读取失败：修复规划（2026-10-28）

状态：`PLAN_ONLY`。本文不含执行。执行需要单独确认。

输入：另一会话诊断 `docs/hw_read_diagnosis_for_session_01a17f45.md`（下称「他会话」）。

## 1. 决定

**采用方案 1（代码同步进容器），但不是因为「消息类型不匹配」。**

理由：方案 1 的价值在于**消除环境差异**，与根因判断无关。当前所有真机动作本来就已经在容器里跑
（`servo_delta_move.py` 默认就是 ssh+docker 进容器执行，只有 `--local` 才在本地跑），
所以「本机缺 `servo_controller_msgs`」这个事实对本故障没有解释力 —— 见第 2 节。
但把代码同步过去仍然必须做，因为：
1. 现在每次都靠 ssh 现传脚本，版本不可控；
2. 后续容器内调试（读/写对照）必须在同环境里做；
3. 部署一致性。

在方案 1 之前**必须先做一个 5 分钟的判别测试**（第 3 节 P0），否则会把方案 1 做完还卡在同一个地方。

## 2. 对他会话结论的核对

| 他会话结论 | 我的核对 | 判定 |
|---|---|---|
| 脚本订阅 `servo_states` 时类型不匹配 → 订阅挂 → `hardware_read_failed` | `--source hw` 走的是**服务** `/ros_robot_controller/bus_servo/get_state`（`servo_delta_move.py:246`），不经订阅；订阅只用于 `--source cache` | **不成立** |
| 本机没有 `servo_controller_msgs` | 实测确实没有（`ModuleNotFoundError`） | 事实正确，但与故障无关 |
| 因此 `all_missing=True` | 我的失败信息是 `detail=missing:1,2,3,4,5,6`，来自**服务响应里 position 为空**，不是订阅超时 | **不成立** |
| 容器内 `ros2 topic pub /servo_controller` 能动 → 总线活的 | 这条**很关键**，但我没有复现过（我的写请求都在读阶段就被拒，根本没发出） | **待验证** |

他会话说「ID1 堵转是旧问题、与你无关」——这一点我不同意，理由见第 6 节，但优先级低于判别测试。

**如果「写能动、读为空」被证实**，根因范围就收缩到「控制器到舵机的读通道」，
最可能是舵机的**应答标志**（Hiwonder 总线舵机有 EEPROM 里的 response/return 设置：
关掉后舵机照常执行写指令，但不再回包）或控制器读超时。这条与「全部六轴同时静默 + 缓存 `voltage=0`」吻合。

## 3. 分阶段计划

### P0 判别测试（5 min，1 次小动作，需要你授权）

目的：确定「读死」还是「总线死」。这两条对应的修复完全不同。

```bash
# 容器内，只发一次最小写命令（ID1 从当前值 -5 脉冲，肉眼可见的开合）
ssh pi@192.168.43.185 "docker exec -i -u ubuntu ArmPiUltra zsh -c '
  export ROS_DOMAIN_ID=100; source /opt/ros/humble/setup.zsh
  source /home/ubuntu/ros2_ws/install/setup.zsh
  ros2 topic pub --once /servo_controller servo_controller_msgs/msg/ServosPosition \
    \"{duration: 1.0, position_unit: pulse, position: [{id: 1, position: 295}]}\"'
```

判据（你目视夹爪）：

| 现象 | 结论 | 走向 |
|---|---|---|
| 夹爪动了 | 写通道正常、读通道坏 → **应答标志/读路径** | P1b |
| 夹爪不动 | 总线真的死了 → 供电/线束 | P1a |

安全性：单轴、单次、5 脉冲、夹爪不接触任何物体。若夹爪当前就在 300 附近，改为 +20 更易观察。

### P1a 若「总线死」：硬件路径（我不会执行，需要你做）

1. 关舵机电源（扩展板开关，不是 Pi）等 10 s 再开
2. 逐个按压六个舵机的总线接头（菊花链，任一松则整链静默）
3. 检查电池插头是否虚接
4. 复测：容器内 `get_state` 单舵机 → 有 position 即通过

### P1b 若「写通读死」：读通道路径（这是我认为概率更高的分支）

按顺序做，每步只读：

1. **确认服务返回形态**
   `ros2 service call /ros_robot_controller/bus_servo/get_state ... {cmd:[{id:1,get_position:1,get_voltage:1,get_temperature:1}]}`
   - `success=True` 且全空 → 舵机不回包
   - 有 voltage → 读通道正常，是别的问题
2. **确认应答标志**
   若容器内有厂商工具/示例可读 EEPROM 参数，读 response 位；读不到就跳到 3。
3. **恢复应答标志**（写 EEPROM，需要你明确同意）
   向 ID1 单独写回 response=1，**一次只改一颗**，改完立即读回；
   成功后再逐颗恢复。绝不批量写。
4. **对照验证**：恢复后 `get_state` 六轴应全部有 position，且 `/controller_manager/servo_states`
   的 `voltage` 不再是 0。

风险提示：第 3 步是唯一会写舵机 EEPROM 的操作。写错寄存器可能让舵机不再响应，需要返厂。
所以只在你明确同意、且一次一颗的前提下做。

### P2 代码同步进容器（方案 1 本体，我会执行）

在 P0/P1 判定之后做，避免白干。

```bash
# 本机 → Pi /tmp → 容器 /home/ubuntu/gpd/tools/
rsync -a --delete /ws/tools/arm_visual_servo_external/ pi@192.168.43.185:/tmp/sync_avs/
rsync -a --delete /ws/tools/pure_vision_grasp/        pi@192.168.43.185:/tmp/sync_pvg/
ssh pi@... "docker exec -u ubuntu ArmPiUltra mkdir -p /home/ubuntu/gpd/tools"
ssh pi@... "docker cp /tmp/sync_avs/. ArmPiUltra:/home/ubuntu/gpd/tools/arm_visual_servo_external/"
ssh pi@... "docker cp /tmp/sync_pvg/. ArmPiUltra:/home/ubuntu/gpd/tools/pure_vision_grasp/"
```

不做 `--delete` 的注意事项：容器内 `tools/` 目录可能是只读挂载或含厂商文件，先 `ls` 确认再同步。
同步内容排除：`data/tmp/`（几百 MB 证据）、`log/`、`__pycache__`。

验收（容器内、只读）：
```bash
cd /home/ubuntu/gpd/tools/arm_visual_servo_external
python3 src/human_direct/servo_delta_move.py --deltas=0,0,0,0,0,0 --source hw --tolerance 2 --yes
```
期望 `status=NO_CHANGE_READ_ONLY`；失败则看 `reason`：
- `bus_silent_all_axes` → 回 P1b
- `ros_import_failed` / `hw_service_unavailable` → 环境问题，检查 sourcing

### P3 回到侧视 IBVS

读取通了之后：
```bash
cd /home/ubuntu/gpd/tools/pure_vision_grasp
python3 scripts/side_ibvs.py static --frames 4     # 静态门禁，抖动需 ≤10 px
python3 scripts/side_ibvs.py run --axes 5,6 --probe 10 --max-steps 3 --yes
```

## 4. 顺带必修的两个 bug（与硬件无关，但要一起改）

1. **ID1 开合越界**（我引入的）
   `12_hw_*`/抓取脚本里 `open_grip()` 用固定 `-260`，会把 ID1 推到约 200，低于实测机械开限 220。
   改：所有 ID1 目标一律 `clamp(target, 222, 500)`，越界直接拒绝，不发指令。
2. **`servo_delta_move` 的 cache 语义标注**
   `/controller_manager/servo_states` 是命令目标缓存、不是硬件角度。已在 `state_semantics` 注明，
   但 `side_ibvs`/`tool_pixel_calib` 的日志里没带这条，容易误读。补进日志字段。

## 5. 验收标准

| 层 | 判据 |
|---|---|
| 读通道 | 容器内连读 12 次（间隔 8 s）**全部成功**；`voltage` 非 0 |
| 缓存 | `/controller_manager/servo_states` 的 position 随动作变化 |
| 部署 | 容器内脚本与本机 git 版本一致（比对 sha256） |
| IBVS | 静态抖动 ≤10 px；探针测出非零增益（ID5 的 dx/p 应 ≥0.5 px/pulse） |

## 6. 我不认同他会话的一点（保留）

他会话说 04:24 掉线与 00:49 的 ID1 堵转无关。我认为时间上仍可疑：
00:49 那批测试里 `open` 用了 −260，反复把夹爪顶到机械限位；04:22 之后的探针只是压垮它的最后一步。
但这条现在无法证伪，也不影响修复顺序 —— 只要 P0 判为「写通读死」，那堵转只是诱因，不是当前故障。

## 7. 需要你决定的三件事

1. **P0 是否授权**（一次 5 脉冲夹爪动作，肉眼可见）
2. **P1b 第 3 步（写舵机 EEPROM 恢复应答标志）是否授权** —— 这是唯一不可逆风险点
3. 同步时是否允许 `--delete`（我倾向不允许，先 diff 再同步）

---

# P0 执行结果（2026-10-28 05:35）

## 做法

读一次确认总线静默 → 腕部相机拍一帧 → 容器内发布 **一次** `ServosPosition{id:1, position:280, duration:1.0}`
→ 再拍一帧 → 比对两指尖在腕部图中的间距。

选腕部相机做判据，因为它是**独立于舵机读取链路**的观测：
即使 `get_state` 全空，图像仍然能看到夹爪是否张合。

## 结果

| 时刻 | 左指尖 u | 右指尖 u | 间距 |
|---|---:|---:|---:|
| 写之前 | 281.9 | 483.3 | **201.4 px** |
| 写之后（ID1=280） | 214.8 | 565.7 | **350.9 px** |

间距变化 149.5 px，两端同时向外扩 —— **夹爪张开了，写指令被执行了**。

同时：

| 检查 | 结果 |
|---|---|
| `bus_silent_all_axes` 基线 | 复现 |
| `get_state` 单舵机全字段 | `success=True`，`present_id`、`position`、`voltage`、`temperature` 全空 |
| 控制器日志 | 无 error / 无 serial 异常 |
| 竞争总线用户 | 无（`set_state` 订阅者 1 个，就是控制器自己）|
| `/dev/rrc` 持有者 | 仍只有 `ros_robot_controller` |

## 结论（P0 判定）

**写通道正常，读通道死。**

- 舵机执行命令，但**连自己的 ID 都不回报**（`present_id` 为空）→ 不是"位置字段解析问题"
- 这排除了「供电轨死」「线束断」「USB 适配器坏」—— 那些都会让写也不动
- 剩下的可能：舵机应答开关被关（EEPROM 或运行时状态），或控制器读请求/读线程失效

## 对原计划的影响

原计划的 P1a（硬件断电/查线束）**降级**：不是供电问题。
P1b（读通道）**升级为主路径**，但顺序调整 —— 先做零风险的两步，再考虑写 EEPROM：

### P1b-1（零风险，先做）用缓存回读继续干活

`servo_delta_move` 有 `--source cache`：读 `/controller_manager/servo_states`（**命令目标缓存**，
不碰总线）。它今天实测可用（返回 `NO_CHANGE_READ_ONLY`）。

含义：**整条作业链可以在读通道坏的情况下继续跑**，代价是
- 失去「到位确认」（缓存只反映命令目标，不反映实际到达）
- 失去 `STALLED` 接触判据
- 保留「越界保护」（缓存值仍可做 excursion 检查）

补偿：用视觉闭环（腕部 + 侧视）当到达判据 —— 本来就是最终判据。

### P1b-2（低风险）确认应答开关

在有厂商读工具的前提下读 EEPROM 的 response 位；读不到就跳过。

### P1b-3（高风险，最后做）写回应答位

一次只改一颗、改完立即读回。仍然需要单独授权。

## 下一步请求

1. 授权用 `--source cache` 做一次最小动作验证（夹爪 ±20 脉冲，肉眼可见）
2. 通过后，把 `side_ibvs.py` / `tool_pixel_calib.py` 的 move 通道改成 `--source cache`，
   继续侧视 IBVS（今晚没做完的那条）
3. 读通道的根因（应答位 / 控制器读线程）另开一条线，不阻塞抓取
