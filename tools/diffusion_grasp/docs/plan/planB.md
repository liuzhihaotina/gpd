# B' 全参两轮（结论：不升级生产）

（原 `20261121_planB_action_expert.md` / `20261121_planB_results.md`，已并入本文，
原文在 git 历史里：`git show <commit>:docs/plan/20261121_planB_results.md`）

## 做法

```text
VLM（PaliGemma 2B）保持 LoRA，action expert（311M）全参
config = train_ours_ft，action_expert_variant="gemma_300m"
起点 SLA_base 12.47 GB
```

依据是外部真机对照（arXiv 2610.37170：LoRA 4/110 vs action-expert 全参 130/200）。
但那份实验的基座是 SmolVLA/小模型，我们的数据量与任务分布不同。

## 结果（离线 51 集干净集）

| 模型 | peak_lr | 步数 | per-step ID4 | per-step ID5 | net ID4 | net ID5 |
|---|---|---|---|---|---|---|
| ours6（LoRA，生产） | — | 25k | **11.6** | **13.2** | **38** | **62** |
| ours7 | 2.5e-5 | 15k | 10k→15k 退化 20.5 | — | 126 | — |
| ours8 | 1e-5 | 12k | 10.3 | 14.1 | 27 | 71.6 |

```text
ours7：后 5k 步过拟合（per-step ID4 11.2 → 20.5，net 34 → 126）
ours8：退化消失，但只是与 LoRA 打平，没有量级提升
ours8 + BLEND=4：原始抖动 18.1 > ours6 16.3，混合后平滑度相当、跟踪更差
```

## 结论

```text
16 物体混合、每物体约 36 集 的条件下，全参照样过拟合
→ B' 不升级生产，生产维持 ours6/24999
→ ours8/11999 保留作可选对照，不再追加全参训练
```

**判据的教训**：loss 与开环误差看不出来（两轮 loss 都 0.0015 量级），
只能用 per-step 与 net 两个离线指标 + 真机。

## 复现命令

```bash
cd /root/sla/SLA && PYTHONPATH=src SLA_FT_STEPS=12000 SLA_PEAK_LR=1e-5 \
  SLA_DECAY_STEPS=12000 SLA_SAVE_EVERY=6000 XLA_PYTHON_CLIENT_MEM_FRACTION=0.92 \
  venv/bin/python scripts/train.py train_ours_ft --exp_name ours8
```

checkpoint 按 config 分组：`ckpt/train_ours_ft/ours8/`。
