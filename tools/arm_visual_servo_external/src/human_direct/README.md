# 人工指导脚本

## 目录

- `servo_delta_move.py`：单舵机相对增量（cache）或硬件闭环（`--source hw`）。
- `servo_driver_watchdog.py`：驱动心跳看门狗（只读）。
- `capture_red_block_rgb.py`：红色木块 RGB 定位（只订阅图像，不控臂）。
- `resident_servo_node.py` / `resident_servo_core.py` / `resident_servo_ctl.py`：容器内常驻视觉伺服节点（多轴 DLS 闭环，仅 ID3–6，默认 dry-run）。

已移除：`prepare_single_axis_move.py`（旧 HOLD 预览，已被取代）及其测试；
移除记录与备份见 `data/changes/20261025_human_direct_cleanup/`。

## 红色木块 RGB 定位

`capture_red_block_rgb.py` **仅订阅已有 RGB 图像**；不启动相机、ROS 驱动、机械臂节点，不读舵机、不控制机械臂。除红色木块，还检测图像底部的两个黑色连通区域，按图像x坐标标记为**左／右夹爪指尖候选**。默认话题：`/depth_cam/rgb/image_raw`。在 ROS2 环境已配置、`ROS_DOMAIN_ID=100` 且话题正在发布时运行：

```zsh
export ROS_DOMAIN_ID=100
source /opt/ros/humble/setup.zsh
source /home/ubuntu/ros2_ws/install/setup.zsh
python3 /path/in/container/capture_red_block_rgb.py --output-dir /ws/tools/arm_visual_servo_external/data
```

`/path/in/container/` 要替换成脚本**实际所在的容器路径**。默认输出目录是 `/ws/tools/arm_visual_servo_external/data/tmp/`；仅当该路径确实挂载到运行脚本的环境且可写时可用。脚本不自动 SSH、挂载或复制文件。每次运行**直接替换同名**`raw_rgb.png`、`annotated.png`和`result.json`（结果最后替换）；要保留旧结果，先自行备份或指定其他输出目录。三文件不是单次原子事务，消费结果时应校验`result.json`中的`raw_rgb_sha256`。无图像、旧帧或多处大红区返回 `HOLD`，命令退出码 2。生产 ROS 环境需提供 `rclpy`、`sensor_msgs`、`numpy` 和 `Pillow`；不依赖 `cv2`。

只测离线历史图（本机可运行，不接机器人）：

```bash
python3 /ws/tools/arm_visual_servo_external/src/human_direct/capture_red_block_rgb.py \
  --input-image /ws/docs/真机/tmp/data/visual_approach_observation_20261023_123202/rgb.png \
  --output-dir /ws/tools/arm_visual_servo_external/data
```

输出文件放在指定目录：`raw_rgb.png`（未画标记的 RGB）、`annotated.png`、`result.json`。`annotated.png`沿**整幅画面顶部和左边**绘制像素坐标轴与主/副刻度：原点`(0,0)`、最右像素`x=width-1`、最下像素`y=height-1`；同时标出画幅宽高`W/H`，单位px。`result.json.pixel_axes`记录坐标轴端点及主刻度间距。这不是相机三维坐标系或机器人基座坐标系。

- `center_xy_px`：最大连通红区的像素质心，不是木块物理中心或抓取中心。
- `bounding_box_corners_xy_px`：黄色方框（红区**轴对齐外接框**）左上、右上、右下、左下四角的像素坐标；不是实物四角。图上不再画红色轮廓四个极值点，JSON也不记录它们。
- `gripper_tip_candidates.left/right.center_xy_px`：底部左／右黑团**像素质心**；各自还记录`bounding_box_xyxy_inclusive_px`、`pixels`、`touches_image_border`。它们只是指尖**候选代理**，不是已验证的指尖末端或接触点。
- `gripper_tip_candidates.complete_visible`：两个黑团是否均不触边。触边时仍绘制并记录候选，但状态为`TWO_TIP_CANDIDATES_CLIPPED`，不得将其用于接触几何或抓取对中。
- `provenance`：ROS 消息来源与时间戳，或明确标记为离线输入。相机时间戳不等于已认证的单调采集时间；不会伪造六轴硬件状态。

- `annotated.png` 内含：像素坐标系与刻度、红块框/绿心/`red (x,y)`、底边两个夹爪候选的外框+圆心+十字。**不画图例框、不画四角文字、不画左右指尖文字**；这些数值在 `result.json`（`detection.bounding_box_corners_xy_px`、`gripper_tip_candidates.left/right`、`annotation_legend`）。只有 bbox 底边 ≥0.88×高度 的暗色块才算夹爪候选，其余记入 `ignored_non_bottom_components`（不画）。同样的文本记录在 `result.json.annotation_legend`，用于核对图片信息。
`data/tmp/`根目录现有结果为归档图离线重放，**不是真机实时采集**；本脚本运行后会覆盖其中同名三份结果。图像质量不良时定位可能错误；定位结果不授权视觉伺服动作、下降或夹取。

## 单舵机相对增量运动（真机，会动）

`servo_delta_move.py` 默认远程：`ssh pi@192.168.43.185` → `docker exec ArmPiUltra` → source ROS2 → 读 `/controller_manager/servo_states` 得当前 pulse，算 `目标 = 当前 + delta`，向 `/servo_controller`(`servo_controller_msgs/msg/ServosPosition`) 只发**一条**该舵机 pulse（消息格式同 `手动调节位姿.md` 的 home 消息），随后回读话题。

```bash
# 只读：读状态 + 打印计划，不发消息
python3 /ws/tools/arm_visual_servo_external/src/human_direct/servo_delta_move.py --delta -10 --dry-run
# 真动：+10（ID1 方向 300=张开，~550=闭合，+ 表示夹紧）
python3 /ws/tools/arm_visual_servo_external/src/human_direct/servo_delta_move.py --delta +10 --yes
# 容器内已 source ROS
python3 /ws/tools/arm_visual_servo_external/src/human_direct/servo_delta_move.py --delta 10 --yes --local
```

- `--delta` 带符号，`10`/`+10`/`-10` 等价；默认 `+10`。`0` 和非数字拒绝。**增量本身不设上限**，只校验 `当前+delta` 落在 `[--min-pulse, --max-pulse]`（默认 0..1000）；越界拒绝，不做钳位。
- `--servo-id` 默认 1（夹爪），可选 1–6；消息只含该舵机，其他轴不动。
- 真动需 `--yes` 或终端输入 `yes`；非 tty 且无 `--yes` 一律拒绝。
- 回读偏差 > `--tolerance`（默认 8）→ `MOVED_FEEDBACK_MISMATCH`、退出码 2；夹爪顶住物体属正常，脚本**不重试**。
- 防“读到上一步旧缓存”：发布后必须收到**发布之后新产生**的样本才接受（`feedback_from_post_publish_sample`），并加容器内 `/tmp/servo_delta_move.lock` 单实例锁（并行运行直接 `REFUSED: another_instance_running`）。因此顺序执行 `+10`、`+10` 会以上一步目标为基准继续累加，不会重复发同一个目标。
- 防“重复发上一步目标”：容器内 `/tmp/servo_delta_move_state.json` 记录上次成功发送的目标；若本次算出的 `当前+delta` 与它相同（典型原因：读到的缓存还是旧的），直接 `REFUSED: duplicate_target_equals_last_sent`，不发消息。确需重发同一目标时加 `--allow-duplicate`。
- 真值对照（2026-10-25 只读测）：缓存 `ID1=290`，`/ros_robot_controller/bus_servo/get_state` 硬件回 `303/303/304`（差 +13/+13/+14），单次 7–8ms；2026-10-22 历史为缓存 300/硬件 235（差 −65）。**差值不固定，不能当常数补偿。** 该服务走无超时 `queue.get(block=True)`，丢回复会冻结单线程驱动节点。
- 语义限制：`/controller_manager/servo_states` 是控制器保存的**命令目标缓存**，不是独立硬件角度实测（见 `docs/真机/tmp/plan/舵机反馈来源审查_命令缓存语义.md`）。所以 `after_pulse` 只能证明目标已写入缓存，不等于机械轴已到位；输出字段 `state_semantics` 明示这一点。
- 退出码：0 成功/`DRY_RUN`，2 拒绝或失败。JSON 含 `current_pulse`、`delta_pulse`、`target_pulse`、`after_pulse`、`all_pulses`、`message_sent`。
- 连接配置读 `/ws/docs/真机/tmp/commands/command_config.py`，环境变量优先；密码不打印。
- 物理动作：先 `--dry-run` 看当前值；手离夹爪，随时可断电。回 home/绝对位姿仍用文档六轴消息。
- 执行前心跳：inner 程序先调 `/ros_robot_controller/get_parameters`（不碰串口，健康时 1–6ms）；超时/无服务时**真动直接拒绝**（`driver_heartbeat_failed_no_safe_move`），`--dry-run` 仍出计划并显示 `driver_heartbeat`；`--skip-heartbeat` 可跳过。
- 标定库：`data/calibration/visual_servo_axis_map.json`（+README）。当前实测：ID6 正脉冲→红块右移（`sign_x=-1`，≈1.55 px/硬件脉冲），ID5 正脉冲→红块下移（`sign_y=-1`，≈1.08 px/硬件脉冲）；命令→硬件≈0.93；有效最小步 ≥10 脉冲。`visual_servo_plan.py`/`visual_servo_loop.py` 默认符号与增益已按此更新。
- 纯 RGB 视觉靠近：`visual_servo_rgb.py`（不用深度/IK/手眼）。居中用 ID6/ID3；居中后用 ID5（必要时 ID4）试步，以红块 bbox 宽度为准：变宽保持、变窄反向、两次无变化换轴。绝不发 ID1/ID2；默认 dry-run。
  ```bash
  python3 .../visual_servo_rgb.py --tag rgb1
  python3 .../visual_servo_rgb.py --execute --yes --max-cycles 4 --tag rgb1
  ```
- 靠近抓取准备点（不闭合）：`visual_servo_approach.py` 每轮抓图+深度，未居中用 ID6/ID3 修，居中后用 ID5 负脉冲靠近；默认 dry-run，执行需 `--execute --yes`；支持 `--target-depth-mm`、总脉冲预算、深度不下降/块丢失停止。绝不发 ID1/ID2。
  ```bash
  python3 .../visual_servo_approach.py --tag dry1
  python3 .../visual_servo_approach.py --execute --yes --max-cycles 3 --tag approach1
  ```
- 视觉闭环（默认 dry-run）：`visual_servo_loop.py` 每轮抓图→规划→（可选）小步移动→再抓图。默认只输出 `planned_deltas`，不发命令；执行需 `--execute --yes`，并受 `--max-step`(3)/`--max-total-step`(12)/`--max-iters`(3)/发散检测限制。
  ```bash
  python3 .../visual_servo_loop.py --tag dry1
  # 标定探针（需确认）：python3 .../visual_servo_loop.py --execute --yes --max-step 1 --max-iters 1 --max-total-step 2
  ```
- 视觉规划 dry-run：`visual_servo_plan.py` 读一帧（`--live`/`--image`/`--result`），用红块中心与参考点（指尖中点/图像中心/指定点）算像素误差，打印建议步长（默认 x→ID6、y→ID5，0.2 pulse/px，±10 上限，死区 4px）。**不发送任何命令**，输出 `executable=false`、`calibration=provisional_unverified`；像素→舵机映射尚未标定。
  ```bash
  python3 .../visual_servo_plan.py --live --tag plan1
  python3 .../visual_servo_plan.py --result data/tmp/visual_move_.../before/result.json
  ```
- 动前/动后抓图联动：`capture_around_move.py`。先在容器内抓一帧红块识别，读 6 轴硬件值，再（可选）调用 `servo_delta_move.py`，等 `--post-settle` 后再抓一帧并读 6 轴，全部写入 `data/tmp/visual_move_<UTC>[_tag]/`：
  ```
  before/{raw_rgb.png,annotated.png,result.json}
  after/{...}
  arm_before.json arm_after.json move.json summary.json MANIFEST.json
  ```
  ```bash
  # 只抓前后，不动
  python3 .../capture_around_move.py --no-move --tag baseline
  # 动 ID1 +20 并记录
  python3 .../capture_around_move.py --source hw --deltas 20,0,0,0,0,0 --tolerance 3 --yes --tag id1p20
  ```
  真动需 `--yes`（或 `--dry-run`/`--no-move`）；`summary.json` 含红块像素中心前后差、夹爪指尖候选、6 轴硬件前后值与差值、move 状态。退出码：证据完整且动作成功 0；证据完整但动作失败/STALLED 为 2（目录保留）。
- 一次调用覆盖 6 轴：`--deltas "d1,d2,d3,d4,d5,d6"`（ID1..ID6，允许 0）。
  6 轴全部读取；只有 `delta != 0` 的轴会写入发送消息，0 变动轴只读并报告（`sent=false`），
  因为 hw 模式读数是硬件单位、与命令单位有偏移，重发 0 轴可能把它带跑。
  全 0 时状态为 `NO_CHANGE_READ_ONLY`，不发消息、无需 `--yes`。
  ```bash
  # 只读 6 轴
  python3 .../servo_delta_move.py --source hw --deltas 0,0,0,0,0,0
  # 只动 ID1 +10，其余读取但不发
  python3 .../servo_delta_move.py --source hw --deltas 10,0,0,0,0,0 --tolerance 3 --yes
  ```
- 硬件闭环（需 2026-10-25 部署的 bounded 读 SDK）：`--source hw`。先读硬件真值，`goal=hw+delta`，每轮 `command += clamp(goal-hw, ±max_step)` 后重发并回读，直到 `|goal-hw|<=tol`。命令值积分是为了吸收实测的命令↔读数偏移（约 −11）与增益（约 0.76）；直接发 `hw+误差` 会停在偏移处（实测 STALLED）。
  ```bash
  # 只读计划
  python3 .../servo_delta_move.py --source hw --delta 10 --dry-run
  # 闭环，容差 3
  python3 .../servo_delta_move.py --source hw --delta 10 --tolerance 3 --yes
  ```
  参数：`--max-iters`(8)、`--max-step`(100)、`--stall-iters`(3)、`--stall-pulses`(2)、`--hw-read-timeout`(1s)。读失败→`REFUSED hardware_read_failed`；无进展→`STALLED`；超轮数→`CLOSED_LOOP_UNREACHED`。夹爪卡住物体会表现为 STALLED（位置不动），不是"夹住了"。
- 冻结监测与恢复：`servo_driver_watchdog.py`（只读心跳，判定 `healthy/frozen_suspected/node_absent`）日志在 `data/tmp/servo_driver_watchdog.jsonl`，异常写 `data/tmp/servo_driver_incidents.jsonl`；每次运动运行写 `data/tmp/servo_delta_runs.jsonl`，容器内还有 `/tmp/servo_delta_move_journal.jsonl`。恢复只重启 `ros_robot_controller`（`kill` + `ros2 run`），步骤见脚本 `--help` 与会话记录；重启会执行厂家初始化写，且停机期间缓存与硬件会分叉。

## 常驻视觉伺服节点（真机，--execute 时会动）

容器内常驻进程持有 RGB 订阅、硬件读 client、`/servo_controller` publisher，本地跑闭环；宿主机每条命令一次 SSH。

- 特征：红块质心 `u,v` 与 `s=sqrt(像素数)`；目标 `f*` 用 `teach` 在人工摆好的抓取前位姿采集（中值，存 `/tmp/resident_servo/goal.json`）。
- 控制：`dq = -gain·Jnᵀ(JnJnᵀ+μ²I)⁻¹e`，多轴同时动，默认轴 6,5,3，可选 4；可选 Broyden 在线修 J。默认 J 来自 `dual_grasp_20261025_225553_auto1` 11 步最小二乘，只在该姿态附近有效。
- 永不发 ID1/ID2。占用 `/tmp/servo_delta_move.lock`，节点运行时 `servo_delta_move.py` 会被拒绝；用完 `quit`。
- HOLD 条件：心跳失败、图像过期/非动作后新帧、硬件读失败、偏离起点超 `max_excursion`、越 0..1000、轴不跟随、误差连续增大、块丢失/触边/多红区、`s` 超目标过多、周期数/时长上限。HOLD 只停止发送，舵机保持最后目标，不回退。

```bash
H=/ws/tools/arm_visual_servo_external/src/human_direct/resident_servo_ctl.py
python3 $H deploy && python3 $H launch
python3 $H teach                       # 夹爪已在理想抓取前位姿时
python3 $H start && python3 $H watch   # dry-run：只出 proposal
python3 $H start --execute --yes --param max_step=8 && python3 $H watch
python3 $H stop | quit ; python3 $H pull   # 证据拷回 data/tmp/resident_servo_<utc>/
```

离线测试：`tests/test_resident_servo.py`（检测对照归档图、线性仿真收敛、30% 模型误差+Broyden、反号 J 必 HOLD、dry-run 不发令）。真机未运行。
