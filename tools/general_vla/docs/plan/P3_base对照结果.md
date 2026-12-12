# P3 对照：pi05_base vs pi05_droid 零样本（2026-12-12）

同 885 帧（labels_holdout60）、同口径、同映射。base：horizon 50，base 自己的 droid norm_stats（sha256 508e75bb…，与 droid 版 4460B 不同源），进程内 bf16，峰值 6.97GiB，147ms/帧（horizon 50 后缀更长，比 droid 95ms 慢）。

## 结果
| 指标 | pi05_base | pi05_droid | ours20a 教师 |
|---|---|---|---|
| chunk0 MAE (pulse) | **128.0** | 168.8 | 8.3 |
| chunk0-14 MAE | 132.1 | 177.6 | — |
| ID2 腕滚方向 | 38% | 40% | — |
| ID3 腕俯方向 | 70% | 70% | — |
| ID4 肘方向 | 83% | 84% | — |
| ID5 肩方向 | 38% | 39% | — |
| ID6 底座方向 | 32% | 35% | — |
| 夹爪方向 | **60%** | 37% | — |

## 判读
1. **droid 偏置证实**：base MAE 128 < droid 168.8（低 24%）。DROID 微调给底座加了 Franka 本体偏置，跨本体反而更差。
2. **接近段意图来自底座预训练，不是 droid**：ID3 70% / ID4 83% 两者几乎相同——视觉运动先验是 π0.5 预训练给的。
3. **夹爪 base 60% vs droid 37%**：droid 的夹爪宽度/时机语义跨本体有害；base 夹爪方向高于随机，有一定通用开合意图。
4. 两者都远差于教师 8.3——**零样本不可用判定对 base 同样成立**，后训练仍是兑现路径。
5. **LoRA 起点应选 pi05_base**（官方微调基座，跨本体偏置更小），不用 droid。与 openpi 官方 fine-tuning 用法一致（weight_loader 指 pi05_base）。

## 对决策点的影响
- 选项 B 完成：排除了「零样本差只是 droid 偏置」的替代解释——base 也差 15 倍于教师，差的主因是本体/动作语义鸿沟，LoRA 必要性不变。
- LoRA 若投：起点 pi05_base，857 集转 π0.5 格式，norm_stats 重算（自有脉冲统计），验收判据=新物体零示教成功率显著高于 w128 学生。
- 云实例克隆中（用户侧），本对照结论供云上训练配置参考。

## 复现
`bash src/command/11_fetch_pi05_base.sh` → `12_convert_base_to_openpi.sh` → `13_eval_base_offline.sh`（自动停/恢复 droid 服务）。
结果 JSON：log/p3_pi05_base_zeroshot_*.json。
