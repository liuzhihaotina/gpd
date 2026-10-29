# DAgger 接管操作手册

## 一句话

**策略每步给一个建议动作，你按回车采纳，或者直接敲你想要的数字。** 你的纠正会被
记成「这个观测下应该这么动」，重训后就学会了。

## 启动

```bash
cd /ws/tools/pure_vision_grasp
python3 scripts/dagger_collect.py \
  --model data/bc_v4/model.pt \
  --out-root data/抓取红木块序列集合/位置3/采集_20261029 \
  --steps 12
```

## 每步你会看到

```
[03] 位形 3=138 4=834 5=557 6=495  u=408.9 y_top=266
      策略建议 Δ3=+14.7 Δ4=-0.3 Δ5=-27.2 Δ6=-0.8 close=-0.08
  你的选择 >
```

`位形` 是当前舵机值，`策略建议` 是模型想动的量（pulse），`close` > 0.5 表示它想闭合。

## 你能敲的

| 输入 | 含义 |
|---|---|
| **回车** | 采纳策略的建议（原样执行） |
| `5=-30 3=+10` | **纠正**：本步只动 ID5 −30、ID3 +10，其余不动 |
| `6 = -5` | 同上（等号两边空格无所谓） |
| `ID4=12` | 同上（可以带 ID 前缀） |
| `k` | 本步不动，继续（等于「先别动，我再看看」） |
| `c` | 现在闭合夹爪 |
| `p` | 再显示一次策略建议 |
| `q` | 放弃本集（什么都不执行） |

**动作轴只有 3、4、5、6**，ID1 只能用 `c` 闭合（避免把夹爪当成普通轴乱推）。

## 判断该纠正什么

| 现象 | 该给什么 |
|---|---|
| 策略想动但方向错（比如该抬腕它往下压） | 你给对的轴和量 |
| 策略建议太小、舵机根本不动 | 给一个大到能动的最小步（ID4/ID5 要 ≥25~30） |
| 策略要冲过头了 | 给反方向的小量，或 `k` 让它停下 |
| 已经夹在木块两侧 | `c` |

## 一集结束

1. 脚本会打印目录和「人工介入 N 步」
2. **做抬升验证**（这样才知道成功还是失败）：
   ```bash
   python3 -c "
   import sys; sys.path.insert(0,'scripts')
   from step_client import StepChannel
   with StepChannel() as ch:
       ch.call({'cmd':'apply','deltas':{'3':-30}})
   "
   ```
   木块跟着起来 = 成功
3. 写标签：
   ```bash
   python3 - <<'PY'
   import json, pathlib, sys
   d = pathlib.Path(sys.argv[1] if len(sys.argv)>1 else '.')
   (d/'label.json').write_text(json.dumps(
       {'success': True, 'label_source': 'human_after_dagger'}, ensure_ascii=False))
   PY
   ```
4. 复位：`cd .../位置3 && bash reset_after_grasp.sh`

## 一轮完了重训

```bash
cd /ws/tools/pure_vision_grasp
python3 scripts/merge_datasets.py data/抓取红木块序列集合
python3 scripts/train_bc.py --train-pos 1,2,3 --val 5 --epochs 400 \
        --prev-action --out data/bc_v5
```

然后把 `--model data/bc_v5/model.pt` 再跑一轮，**位置3 应该比上轮少介入**。

## 建议的节奏

| 轮 | 集数 | 时长 | 目标 |
|---|---|---|---|
| 1 | 8–10 集，只做位置3 | 20–30 min | 把「认成位置2」这类错误纠正掉 |
| 2 | 8–10 集，位置1/2/3 各 3 | 20–30 min | 防止纠正过头忘了别的 |
| 3 | 看情况 | — | — |

每轮重训只要 1 分钟，所以**宁多跑一轮，不要一次采很久**。

## 和手动单步（hil_cmd.py）的区别

- `hil_cmd.py`：完全由你操作，不含策略建议 → 数据是纯示范
- `dagger_collect.py`：**策略先说，你来改** → 数据是「从策略的错误状态出发的正确动作」，这正是 DAgger 要的
