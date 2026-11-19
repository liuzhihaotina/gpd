# diffusion_grasp

ArmPi Ultra 腕部 RGB 抓取。目标是任意物体、任意桌面和光照。
目前有两条路线：通用探针专家（规则 + 标定 + 开源检测器）和学习策略（BC，Diffusion Policy 待对比）。

**当前状态和真机记录：[`docs/status_20261101.md`](docs/status_20261101.md)**

## 怎么跑

都在本目录执行。涉及机械臂的命令先加 `--dry-run` 看打印。真机运行时操作者必须在旁边。

```bash
# 抓一个物体（检测器跑在云服务器上，服务器要开着）
python3 scripts/expert_any.py --prompt "a wooden block" --dry-run
python3 scripts/expert_any.py --prompt "a wooden block" --lift 30

# expert_any 抓完会自己放回原处、松爪、回 HOME（--keep 才保持夹着）。
# 夹着物体时不要用 reset_after_grasp.sh：它在原地松爪，物体会从空中掉下来。

# 专家批量采集（一个物体一批）
python3 scripts/collect_expert.py --prompt "a wooden block" --object big_wood_block --background plain --lighting normal --n 10

# 学习策略 v2（每步按回车，闭爪按 c）
python3 scripts/run_v2.py --model models/v2_all_20261101/model.pth

# 标定：HOME 记录 → 手动对位 → 记录，重复后拟合（--wrist：这一对连 ID2 一起对，用于转腕公式）
python3 scripts/calib_reach.py home [--wrist] | aligned | list | fit

# 重建训练集
python3 scripts/build_dataset.py
```

## 目录

| 路径 | 内容 |
|---|---|
| `scripts/expert_any.py` | 通用专家主流程（单次运行；`run_episode` 供批量采集调用） |
| `scripts/collect_expert.py` | 用专家批量采集：每集摆放→抓取并记录→你确认→复位，存到 `data/collect/` |
| `scripts/arm_kinematics.py` | 正解、反解、桌面检查（单位为舵机 pulse） |
| `scripts/calib_reach.py` | 前后距离标定：记录配对数据并拟合，结果写到 `data/calib_reach/law.json` |
| `scripts/detector.py`、`detect_server.py`、`detect_client.py` | OWLv2 检测：本机 CPU 或云 GPU |
| `scripts/probe_any.py` | 原专家 `probe_grasp.py` 只换检测器；`expert_any` 复用它的通道 |
| `scripts/test_gripper_open.py` | 只动夹爪，测能张开到多少 |
| `scripts/build_dataset.py` | 从 `pure_vision_grasp` 的采集数据重建 `data/episodes`（只读源数据） |
| `scripts/policy_v2.py`、`train_v2.py`、`run_v2.py` | v2 策略：网络、训练、真机执行 |
| `scripts/bc_model.py`、`run_bc_v1.py` | bc_v1（已过时，留作对照） |
| `data/episodes/` | 训练集，87 集；`index.csv` 一集一行；图像不进 git |
| `data/excluded.csv`、`data/manual_exclude.csv` | 排除的集及原因；手动排除改 `manual_exclude.csv` |
| `data/calib_reach/` | 标定配对数据和 `law.json` |
| `data/collect/<日期>/episodes|rejected/` | 专家采集的原始集（`build_dataset.py` 的第二个数据源），图像不进 git |
| `data/expert_runs/`、`data/real_runs/` | 专家和策略的真机运行记录，图像不进 git |
| `models/<名字>/` | 模型说明、训练代码和日志；权重不进 git |
| `docs/archive/` | 早期计划，里面有没实测的目标数字，不要引用 |

## 依赖的外部东西

- `/ws/tools/pure_vision_grasp/scripts`：`step_client`（机械臂通道）、`run_recorded_sequence`（`move_to`、`read_axes`、`ENVELOPE`）、`probe_grasp`
- 云服务器：`~/dg`，里面有检测服务、训练代码和数据。登录方式写在 `docs/服务器登录.md`，这个文件不进 git
- 本机不需要 torchvision：网络用纯 torch 重写了
