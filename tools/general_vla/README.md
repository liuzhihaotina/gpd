# general_vla — 通用语言指令动作模型（局域网执行）

立项：2026-12-11。来源：留言板 192.168.1.187:8765 当日背景评估（快照见 `docs/board_2026-12-11.md`）。

## 结论先行
- 架构：动作模型放 230（本机 RTX 5070 Ti 16.6GB），Pi5+Hailo 只留 VLM/护栏，局域网 websocket 通信。目标从「已教学物体抓取」转向「通用语言指令动作」。
- 首选底座：**π0.5 3B**，官方 openpi **PyTorch 路径**（绕开 JAX/sm_120 风险），`serve_policy.py` websocket 远程推理现成。
- 零样本起点 `pi05_droid`（单臂形态最接近），`pi05_base` 作对照。Kairos 3.2 14B 仅升级项，未经对比不投入。
- 本机已实测：torch 2.10.0+cu128，sm_120 (12,0) CUDA 算子通过；磁盘余 805G。
- 边界：准静态任务（抓放/开关抽屉/推/倒/按）；动态不行；臂缺腕部旋转，拧/翻物理做不了。

## 目录
- `docs/plan/` 立项与阶段计划（含 Q1–Q6 决策、gate、退回路径）
- `docs/board_2026-12-11.md` 留言板原文快照（追溯用）
- `src/command/` 编号脚本，输出自动存 `log/`（时间戳命名）
- `third_party/openpi/` 官方源码 vendored（无 .git，pin commit，见 `third_party/openpi.UPSTREAM.json`）
- 权重放 `/home/dir/models/`（容器内路径；宿主机 `/home/lenovo/work/models`），不进 git

## 快速开始
```bash
bash src/command/01_env_check.sh      # 环境审计
bash src/command/02_fetch_openpi.sh   # 拉官方 openpi 源码（pin commit + sha256）
bash src/command/04_setup_env.sh      # venv：torch cu128(sm_120) + jax CPU + transformers 补丁
bash src/command/05_fetch_lerobot_pi05.sh   # 下 lerobot/pi05_droid fp32（8线程直连+sha256）
bash src/command/06_convert_lerobot_to_openpi.sh  # 键集校验 → openpi bf16 格式
bash src/command/07_bench_infer.sh    # Q3 基准：显存/延迟/10vs3步
bash src/command/08_serve_policy.sh   # websocket 服务 :8000
```

备用：`03_fetch_pi05.sh` 走 GCS 官方 JAX 参数（lerobot 键集不兼容时的退回路线，配官方 convert 脚本）。
