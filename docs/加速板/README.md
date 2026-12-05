# 加速板（Hailo-10H）

Pi 5 + Raspberry Pi AI HAT+ 2（Hailo-10H）的部署、可行性分析与端侧蒸馏方案。

## 目录

| 路径 | 内容 |
|---|---|
| `materials/` | 商家文档、开发者账号（凭据不进 git） |
| `setup/` | 硬件与工具链落地记录（驱动、HailoRT、DFC） |
| `analysis/` | 架构可行性分析 |
| `distill/` | 端侧小策略蒸馏：规划与实验记录 |
| `assets/标注/` | 接口位置标注图 |

## 现状（2026-12-03）

- 硬件：PCIe Gen3 x1 链路正常，`/dev/hailo0`，固件 5.1.1，DEVICE=HAILO10H
- 运行环境：宿主 Bookworm + DKMS 驱动；Python 在 `/opt/hailo-trixie`（trixie chroot），入口 `sudo hailo-run`
- 服务：`hailo-ollama` 常驻 8000（qwen2:1.5b 实测 2.8 s / 20 token）
- 工具链：DFC 5.1.0 验证通过，ResNet18-224 → HEF，设备端 **1.57 ms/帧**

## 关键结论

π0.5 / ours20b（3B，PaliGemma + 300M 动作专家 + 10 步 flow matching）**不能整模型编译**，
原因在图形状（while_loop、自定义 KV、adaRMSNorm），不在算力。
详见 `analysis/pi05-可行性.md`。

## 文档

- `setup/部署记录.md` — 从"检测不到板子"到工具链验证的全过程
- `analysis/pi05-可行性.md` — 为什么不能整模型编译、有哪些替代路线
- `distill/plan.md` — 端侧小策略蒸馏方案（待评审）
