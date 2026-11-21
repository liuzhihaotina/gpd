# 评测集审计（2026-11-21）

## 发现：213 集里有 162 集是训练数据（泄漏）

`data/real_runs/v2_*` 里的目录不只来自验证，采集（`collect_ext.sh`）也会写同一个目录。
把“成功的 run”直接转成评测集，就把训练集的内容又算作考试题了。

已修：
- `promote_run.py` 的泄漏判定原来比对完整 id（`v2_xxx` vs `xxx_dagger` 永远不相等，等于没检查），
  改成比对时间戳（`v2_20261119_130806` ↔ `20261119_130806_dagger`）
- 新增 `promote_run.py --prune` 批量剔除
- 结果：213 → **51 集**（红 28 / 绿 14 / 蓝 5 / 圆柱 4）

## 当前评测集

```text
51 集 / 27 MB，外部帧完整 51/51，缺目录 0
由“真正的验证 run”构成：这些 run 不产生 DAgger 数据，因此不在训练集里
```

已重新上传到服务器 `/root/autodl-tmp/sla/dg/eval_episodes`（旧目录先删除）。

## 影响

之前 ours6 的离线基线（213 集，per-step ID4 13.8 / net ID4 86）**包含了 162 集训练数据**，
数字偏乐观。需要在 51 集上重跑一次才有可比基线。

```bash
# 服务器（先停 serve）
PYTHONPATH=src:packages/openpi-client/src /root/autodl-tmp/sla/venv/bin/python \
  /root/autodl-tmp/sla/dg/eval_ours.py --ckpt .../ours6/24999 \
  --data /root/autodl-tmp/sla/dg/eval_episodes --all
```

## 以后每轮

```text
真机验证成功 → promote_run --run ... （现在会拒绝训练集里的时间戳）
新增评测集前 → promote_run --prune（顺手清一遍）
```
