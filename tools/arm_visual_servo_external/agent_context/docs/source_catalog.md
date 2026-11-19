# Source catalog

本目录按职责分组。不是每个文件都是“临时脚本”；`protocol/`、`runtime/`、`vision/`是可复用库，`tools/`才是离线/验收入口。

## A：静态Owner与真实硬件读取链

目标：未来一次受监督的ID6→5→4→3→2→1静态位置读取。

- `protocol/bounded_servo_readonly.py`：公共协议帧、回复解析、有界读取。
- `protocol/sdk_overlay.py`：归档SDK接收线程、CRC锁存、关闭回收。
- `protocol/static_owner.py`：位置只读顺序、journal/ledger/preflight绑定。
- `protocol/static_read_acceptance.py`：六条结果结构审查。
- `runtime/process_identity.py`：PID/start_ticks/hash实例观察。
- `runtime/fd_ownership.py`：可见进程fd观察。
- `runtime/owner_lock.py`：协作锁；不是串口物理互锁。
- `runtime/session_ledger.py`、`runtime/journal.py`：持久故障/意图日志。
- `runtime/lifecycle_supervisor.py`、`runtime/handover_preflight.py`、
  `runtime/runtime_guard.py`、`runtime/supervised_handover.py`：交接策略和
  watchdog模型；目前没有真实进程执行后端。
- `remote/`：SSH传输、假环境控制面/Owner/RPC，以及真实入口硬拒绝；
  真机端到端静态读取NO-GO。

## B：RGB视觉伺服链

目标：高位物体—夹爪相对误差、动作后新图、局部响应和收敛判断。

- `vision/image_observation.py`：物体候选/图像元数据。
- `vision/gripper_observation.py`：指尖/夹爪代理候选；当前可能边界截断。
- `vision/grasp_reference_qualification.py`：历史参考资格审查。
- `vision/local_image_response.py`：单轴±1数据数值拟合；未认证来源永不产生可执行Jacobian。
- `vision/visual_baseline.py`：本地图像与静态六轴记录绑定审查；
  未认证元数据最多供审阅，不是实时状态或动作许可。
- `vision/visual_action_pair.py`：独立高位探测记录、动作前后双RGB/双六轴
  的只读结构审查；结构通过不认证实际硬件动作。
- `vision/tracking_proposal.py`：ID3..6高位单步候选；仅带live时序证据
  才给出提案，永不执行。
- `vision/readiness_supervisor.py`：视觉/状态新鲜度和HOLD门；不是进程watchdog。
- `vision/object_geometry.py`：纯 NumPy 桌面平面/高度带/体素聚类/OBB；
  含投影顶面 target seed/ROI 选簇；输出 cloud-frame 几何和 quality flags，
  不是机器人位姿或抓取许可。

## 公共层

- `protocol/bus_owner.py`：`Sample`/`Snapshot`和受限总线策略，A/B都引用。
- `authorization/authorization_gate.py`：一次真实静态试验范围包。
- `authorization/static_trial_contract.py`：静态读取与第一脉冲探测分离。
- `remote/live_readiness.py`：本地授权/源码就绪审查。
- 包初始化文件：`*/__init__.py`。

## 规划/候选

- `planning/grasp_candidates.py`：base-frame OBB → top-down 候选 + 开口/桌面/
  workspace/quality 几何门；每个候选 `ik_status=NOT_EVALUATED`，不是可执行计划。

## SDK IK / 候选可行性

- `src/command/13_ik_check_candidates.py` / `.sh`：在机器人容器内纯 import
  `kinematics` 调 `get_ik`/`angle2pulse`；不调 ROS service、不发布舵机、
  不运动。仅用于候选可行性探测；`END_TCP_M` 只是经验工具向量，不是通用 `T_tool_tcp`。

## 临时/离线工具

这些文件不是生产库，不应被视觉伺服运行时直接import作为控制器：

- `tools/replay/`：不同语义的图像/状态重放，不合并：
  - `replay_image.py`：物体候选。
  - `replay_object_gripper.py`：物体+夹爪代理。
  - `replay_tracking_proposal.py`：tracking proposal重放。
  - `replay_visual_baseline.py`：归档RGB与缺失静态结果的绑定审查。
  - `replay_visual_action_pair.py`：归档RGB对照缺失后图/动作/双状态，输出HOLD。
- `tools/fake/`：假Owner、假ROS、归档SDK假串口验收。
- `tools/simulation/`：合成误差/假总线闭环。
- `tools/audit/`：归档SDK生命周期和启动副作用审计；
  `obb_baseline.py`/`obb_overlay.py` 为本地 PCD 的离线 OBB 基线与叠加图；
  `grasp_candidates.py` 为 base OBB 的几何候选生成，不评估 strict IK。

## 明确不合并项

- `image_observation`与`gripper_observation`：物体特征和夹爪参考不同，
  合并会掩盖“物体可见但抓取参考不完整”。
- `production_remote_adapter`：离线FakeRemoteOps顺序模型；生产构造硬拒绝。
- `production_remote_backend`、`production_remote_ops`：生产接线占位，均硬拒绝；
  不能因字段/布尔声明绕过认证与HostOps缺口。
- `lifecycle_supervisor`、`handover_preflight`、`supervised_handover`、
  `runtime_guard`：分别是状态策略、证据组合、fake编排、实例/watchdog模型。
- 三种原有replay工具：输出证据等级不同；baseline与action-pair又分别
  检查静态图/状态绑定和动作前后图/状态绑定，均不执行tracking。
- `run_static_owner_fake_acceptance`与`fake_owner_lifecycle`：前者验证归档
  SDK/协议字节，后者验证进程/账本/fd生命周期。

## 状态标签

```text
公共库       可被A/B引用，但不代表真机安全
A静态链      静态Owner/硬件读取目标
B视觉链      RGB误差/局部响应/提案目标
未完成原型   remote/和部分runtime执行后端
临时工具     tools/，只做回放、仿真、审计、fake验收
```
