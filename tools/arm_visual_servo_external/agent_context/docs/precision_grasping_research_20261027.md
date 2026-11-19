# 任意物体精准抓取调研

日期：2026-10-27  
状态：`WEB_RESEARCH_ONLY`  
授权：不构成真机运动、标定写入或部署许可。

范围：arXiv、GitHub、官方项目页。未做本机硬件实验；报告数字均来自论文/项目页，不是本项目实测。

## 结论

1. **有方案，但没有“任意物体 + 毫米级”的单一模型。**
2. 限定“桌面、不透明、刚性、夹爪能容纳、5-DOF 可达”时，当前方法抓取成功率可到 90% 以上；3–5 mm 精度取决于标定、TCP、深度和回差，不取决于抓取网络。
3. 本项目 ArmPi 为 **5-DOF + 平行夹爪**，不能实现任意 6D 姿态。6-DoF 抓取候选必须经过严格 IK、碰撞、开口和桌面间隙过滤；多数候选会不可达。
4. 当前第一瓶颈是 **厂家标定是否真正生效、坐标链是否一致**，不是缺少 GraspGen/AnyGrasp。先做标定验证，再评估换模型。

## 方案对比

| 路线 | 代表 | 报告指标 | 许可/算力 | 适用性 |
|---|---|---|---|---|
| 6-DoF 抓取生成 | **GraspGen-X** (2026) | 2B grasps；32 种程序化夹爪；零样本新夹爪 | 代码 Apache-2.0；权重看 HF；需 GPU | 最接近“任意夹爪”的开源基础模型；需夹爪 URDF + swept volume |
| 6-DoF 抓取生成 | **GraspGen** (2025) | FetchBench +17%；GPU 约 20 Hz（TensorRT 前）；21× 更少内存 | NVIDIA 非商业；需 CUDA | 只支持 Franka Panda、Robotiq 2F-140、吸盘；ArmPi 夹爪不直接支持 |
| 6-DoF 抓取生成 | **AnyGrasp** | 93.3% 清箱；300 个未见物体；900 picks/h；7-DoF | 需申请 license；CUDA + MinkowskiEngine | 通用性强，但部署重；不保证接触点 mm 精度 |
| 6-DoF 抓取生成 | Contact-GraspNet | unseen clutter >90% | 开源；GPU | 比 GPD 强，但仍需标定链 |
| 经典 6-DoF | GPD | 依点云/workspace 参数 | 开源；CPU | 现有链路；可做候选生成，不是通用解 |
| 2.5D top-down | **GR-ConvNet** | 95.4% household；93% adversarial；约 20 ms | 开源；轻量 | **5-DOF 最实用**；只做俯视抓取 |
| 2.5D top-down | **GG-CNN** | 83% unseen adversarial；88% moved；81% dynamic clutter；最高 50 Hz | 开源；轻量 | 适合闭环；精度略低于 GR-ConvNet |
| 端到端 VLA | **GraspVLA** | 200 ms / 约 9 GB，L40S；零样本开放词汇 | 权重 CC-BY-NC；GPU | 非 mm 级；动作空间需适配/微调 |
| 端到端学习 | LEGO (2025) | 67% zero-shot YCB | 研究代码/权重 | 说明“任意物体”现状约 60–70%，不是 100% |
| 开放词汇部件抓取 | AnyPart | 60.8% cluttered real-world | 研究代码 | 语义部件选择；不是精度方案 |
| 6D 位姿 | FoundationPose / Any6D | 模型/无模型；CAD 或单张 RGB-D anchor | 开源；GPU | 用于精确放置/已知物体，不生成抓取 |
| 工业集成 | Mech-Mind 等 | 深筐无序抓取、暗色/反光 | 商业 | 整套 3D 相机 + 软件 + 集成；成本和接口不同 |

关键点：**抓取成功率 ≠ 接触点精度。** 平行夹爪开口和柔性可以吸收 5–10 mm 误差；论文的 90%+ 不能直接当成 3 mm 定位精度。

## 关键数字

- AnyGrasp：93.3% 成功率，300 个未见物体清箱，900 picks/hour；需 license。
- GraspGen：FetchBench +17%，约 20 Hz，21× 更少内存；非商业许可，3 种夹爪。
- GraspGen-X：2B grasps、32 种夹爪、8000+ 物体；代码 Apache-2.0，权重单独确认。
- GR-ConvNet：95.4% household、93% adversarial、约 20 ms。
- GG-CNN：83% unseen adversarial、88% moved household、81% dynamic clutter、最高 50 Hz。
- Contact-GraspNet：unseen structured clutter >90%。
- LEGO：67% zero-shot YCB。
- GraspVLA：200 ms、约 9 GB GPU 显存（L40S）。
- AnyPart：60.8% cluttered real-world 部件抓取。

## 对本项目的直接含义

### 1. 5-DOF 约束

`docs/真机/跨物体自主抓取完整规划.md` 已确认：ArmPi ID2–ID6 为 5-DOF，ID1 为夹爪；不能实现任意 6D 姿态。  
因此：

- GraspGen/AnyGrasp 的 6-DoF 输出不能直接执行。
- 必须过滤：严格 IK、pitch 限制、ID2 限制、碰撞、开口、桌面间隙。
- 第一优先是 top-down / 固定 pitch 抓取，不是直接上 6-DoF 基础模型。

### 2. 标定链

1° 手眼旋转误差：

- 0.3 m 处约 **5.2 mm**
- 0.164 m 处约 **2.9 mm**

3 mm 接触精度要求手眼旋转误差 <0.5°、TCP ≤2–3 mm，并且深度尺度一致。单点 `OFFSET` 或平面相似变换不能替代标定。

### 3. 深度输入

现有记录：红块区域有效深度约 **8–10%**，20 帧融合约 9.8%。  
GPD/GR-ConvNet/GraspGen 都救不了稀疏、缺失、错尺度的深度。先修深度，再换模型。

### 4. 最小步进

标定库：ID6 约 **1.55 px/硬件脉冲**，有效最小步 **≥10 命令脉冲**。  
约 15.5 px；在当前约 0.164 m 工作距离下约 **4–6 mm**。  
开环单步做不到 3 mm；需要闭环逼近、柔性夹爪/自定心，或更细的机械分辨率。

### 5. 旧平面校正的风险

`/ws/docs/真机/tmp/data/perception_plane_correction_v1.json`：

```text
scale ≈ 1.0896
translation ≈ [-59.6, +24.3] mm
```

这是在旧自标定链上拟合的二维相似变换，`overwrites_hand_eye=false` 但会掩盖坐标链误差。  
**厂家标定验证期间禁止启用该校正，也禁止重新拟合去“通过”验证。**  
只有厂家标定通过单姿态验证、并且用新的独立网格数据后，才能重新评估是否需要平面校正。

### 6. GPD 的定位

GPD 不是根因。它是 2017 经典方法，无语义、无夹爪条件、无学习排序；  
但在干净点云、正确 workspace、正确 TCP 下仍可生成候选。当前失败更可能来自：

- 旧手眼与外参错误；
- GPD hand 原点 ≠ TCP/指尖接触中心；
- 深度稀疏；
- 物体高度/夹持中心用错参考点。

先把标定和 TCP 修正，再决定是否换 GR-ConvNet/GraspGen-X。

## 推荐顺序

```text
厂家标定有效性验证（不动机械臂）
→ 2.5D top-down 离线基线（GR-ConvNet/GG-CNN）
→ 标定/TCP/开口达标
→ 监督真机 top-down 抓取
→ 有 GPU 再评估 GraspGen-X / AnyGrasp
→ 闭环 + 接触/力反馈
→ 最后才考虑 VLA/模仿学习
```

### 为什么先 2.5D

- 与 5-DOF 的 top-down 能力匹配；
- 轻量，CPU 可跑；
- 输出 pixel quality/angle/width，可直接转 3D；
- 失败模式可解释，便于先修标定；
- 不依赖 license 或大显存。

### 6-DoF 何时值得上

- 需要侧抓、堆叠、遮挡、深筐；
- 有 GPU 主机；
- 已完成手眼/TCP 标定；
- 能实现严格 IK/碰撞/开口过滤；
- 能接受 6-DoF 模型的非商业许可或商业授权。

## 来源

- GraspGen: https://arxiv.org/abs/2507.13097 · https://github.com/NVlabs/GraspGen
- GraspGen-X: https://arxiv.org/abs/2606.00998 · https://github.com/NVlabs/GraspGenX
- AnyGrasp: https://arxiv.org/abs/2212.08333 · https://github.com/graspnet/anygrasp_sdk
- GR-ConvNet: https://arxiv.org/abs/1909.04810 · https://github.com/skumra/robotic-grasping
- GG-CNN: https://arxiv.org/abs/1804.05172 · https://github.com/dougsm/ggcnn
- Contact-GraspNet: https://arxiv.org/abs/2103.14127
- GraspVLA: https://arxiv.org/abs/2505.03233 · https://github.com/PKU-EPIC/GraspVLA
- LEGO: https://arxiv.org/abs/2510.12866 · https://lego-grasp.github.io/
- AnyPart: https://arxiv.org/abs/2406.05951
- FoundationPose: https://arxiv.org/abs/2312.08344
- Any6D: https://arxiv.org/abs/2503.18673
- GPD: https://arxiv.org/abs/1706.09911
- Mech-Mind: https://www.mech-mind.com/

## 证据边界

- 本文是网页调研，不是本项目实测。
- 论文成功率不等于本项目成功率。
- 任何模型替换都不授权真机运动、下降、闭爪或标定写入。
- 下一步执行以 `calibration_validation_plan_20261027.md` 为准；该计划当前只允许离线/静态验证。
