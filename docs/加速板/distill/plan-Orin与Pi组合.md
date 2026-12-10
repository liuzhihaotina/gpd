# Orin 与 Pi 的组合方式（2026-12-08 设计稿）

## 0. 结论

```text
推荐：Pi 保留为实时控制器，Orin 作为「大脑」挂在同一局域网
      （Pi 管舵机/相机/安全/学生，Orin 只管 3B 教师）
不推荐：把 Pi 换成 Orin —— 会同时丢掉 Hailo-10H 和学生那条 70 ms 闭环
```

## 1. 为什么不建议直接把 Pi 换掉

| 项 | 保留 Pi | 换成 Orin |
|---|---|---|
| **Hailo-10H（学生 0.43 ms）** | 保留 | **丢失**：AI HAT+ 是 Pi 5 的 PCIe HAT，插不到 Orin |
| 机械臂驱动（ArmPiUltra 容器、servo_controller） | 已验证 | 需在 aarch64/JetPack 上重验（USB 串口权限、容器镜像） |
| 腕部相机 Aurora 930（deptrum 私有驱动） | 已验证 | **风险最高**：厂商 SDK 是否提供 JetPack/Ubuntu 22.04 aarch64 版本未知 |
| 安全网关 / 70 ms 闭环 | 不动 | 全部重做并重验 |
| 教师推理算力 | Orin 提供 | Orin 提供 |
| 失败可回退 | 拔网线即回退 | 需要整机回滚 |

关键点：**Hailo HAT 与 Orin 不可兼得**。当前学生路线的成果（HEF 13 MB / 5.36 ms、
离线 2.6-11.5 pulse）都建立在 Pi + H10 上。

## 2. 推荐的组合（方案 A）

```text
                 ┌──────────── 局域网 (1GbE 直连或交换机) ────────────┐
   Pi 5 + H10    │                                                    │  Jetson AGX Orin 64GB
   · 舵机总线     │  ←  观测(腕图/外视 JPEG + state)  ─────────────────  │  · serve_policy.py :8000
   · 腕部 Aurora  │      ~30-60 KB/帧，1GbE ≈ 1 ms                     │  · 3B 教师（FP16/INT8）
   · D435i        │  ──  动作块 (10×6, float)  →                        │  · 可选：批处理/多模型
   · 安全网关     │                                                    │
   · 学生 w384    │                                                    │
   └────────────────┘                                                  └────────────────────┘
```

通信与改造点（我们代码里已经有唯一入口）：

```text
data/server.txt 现在是 "host port"（云服务器 SSH）
→ 改成 "orin.local 8000"，并且【不走 ssh 隧道】直接连 websocket
   run_v2.py 已有 --server host:port，默认 127.0.0.1:18000（隧道口）
   局域网直连：--server orin.local:8000
```

预期延迟：

```text
Orin AGX 64GB 上 3B π0.5：约 0.8 s/帧（FP16），配 AdaVLA 式步数削减可到 0.3-0.5 s
局域网往返 + JPEG：2-5 ms（相对推理可忽略）
→ 端到端 ≈ 推理时间 + 5 ms
```

## 3. 如果确实想单机（方案 B，换 Orin）

必须按顺序验证，任何一步不过就回退方案 A：

```text
1. JetPack 6.x（Ubuntu 22.04 aarch64）上跑起 ArmPiUltra 的 servo 驱动
   · USB 串口（CH340）设备名、权限、容器 --device 映射
   · ros_robot_controller + servo_controller 能否 launch
2. Aurora 930 相机：向厂商确认 aarch64/JetPack 驱动
   · 没有就换成普通 USB 相机（会丢掉深度，需重新标定 depth_encode 的 K）
3. Hailo：确认放弃（Orin 无对应 HAT）
   · 学生改跑 Orin GPU（w384 8M，几毫秒）→ 反而更快，但要重做部署
4. 安全网关与 70 ms 闭环在 Orin 上重测
5. 只有 1-4 全过，才考虑退役 Pi
```

## 4. 选型建议

| 需求 | 选择 |
|---|---|
| 只想让 3B 教师跑起来、保留现有闭环 | **AGX Orin 64GB 挂局域网（方案 A）** |
| 预算紧、能接受 ~1.5 s/帧 | Orin NX 16GB（3B FP16 6.2 GB 权重 + 激活刚好够） |
| 想单机、愿意重验驱动 | 方案 B，但先确认 Aurora 驱动 |
| 追求最低延迟（0.1-0.2 s） | 不买 Orin，直接在局域网放一台 5070 Ti/5090 主机 |

## 5. 一句话

```text
Orin 是"加法"（给 Pi 加算力），不是"替换"（Pi 的本职是实时控制 + H10 学生）。
先按方案 A 接网络跑通，再决定要不要为单机形态承担驱动重验的风险。
```
