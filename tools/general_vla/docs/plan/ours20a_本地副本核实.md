# ours20a 本地副本核实（回应 Windows 回执第 3 点）

2026-12-12。Windows 回执称「ours20a 权重与 norm_stats 目前在云端（seetacloud），不在 230 本地」——**与本机事实不符，本地副本在且已用于评测**。

## 证据
- 路径：`/home/dir/ws/tools/diffusion_grasp/models/ours20a_29999/`（2026-11-30 落盘）
  - `params/` 6.0G（orbax/JAX 格式：_METADATA、_sharding、manifest.ocdbt、ocdbt.process_0）
  - `assets/ours/norm_stats.json`，sha256 `abf2c3992785b954474a246855f30f1b65e28793258a78f5082215edeef38e62`
- git 1973cc2：「eval: full 60-episode three-way (878 frames) - local teacher 8.3, remote teacher 8.2, student 13.7 pulse; local vs remote differ by 1.4 pulse, confirming the port is faithful」——本地 JAX 教师已在 230 跑通并与云端标签对照过。
- 推理链路：`scripts/eval_three_way.py`（PYTHONPATH=third_party/SLA/src，config `train_ours`，JAX in-process，XLA_PYTHON_CLIENT_MEM_FRACTION=0.8）。
- 对照资产：`/home/dir/ws/backup/sla_distill/labels_holdout60`（云端教师标签 60 集 npz）；`data/eval_offline.txt` 固定 12 集；`data/episodes/*/steps.jsonl` 演示参考。

## 定版口径（12-04 教训）
- 目录名 ours20a_29999 = step 29999 定版；params 无 _CHECKPOINT_METADATA 文件，step 以目录名+git 评测记录为准。
- norm_stats sha256 已写死（上）。P3 对照 MAE 用此本地副本，不再依赖云端实例。
- 注意：ours20a norm_stats 是 LoRA 后自有统计（asset_id=ours），与 pi05_droid 底模的 GCS droid 统计不同源，两者不混用。

## 对 P3 的影响
- 离线对照可全本地做：pi05_droid（PyTorch）vs ours20a（JAX 本地）vs 演示参考，同帧同口径（pulse MAE，chunk[k] 对齐 pose[t+k+1]）。
- JAX 本地教师此前在 sm_120 跑通（eval_three_way），与「JAX sm_120 未验证」的旧印象不符——但主线仍走 PyTorch，JAX 仅用于教师对照。
