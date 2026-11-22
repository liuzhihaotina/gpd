# 已有数据转换报告

## 转换结果

### 统计

- **总集数**: 101 集（跳过 3 个 legacy）
- **成功率**: 93% (89/96 有标签)
- **位置分布**:
  - 位置1: 24 集
  - 位置2: 20 集
  - 位置3: 57 集

### 输出目录

```
data/converted/
├── pos1/          # 24 集
├── pos2/          # 20 集
└── pos3/          # 57 集
    ├── ep_XXX/
    │   ├── steps.jsonl      # 新格式
    │   ├── frames/          # 图像序列
    │   ├── label.json       # 成功标签
    │   └── meta.json        # 转换元数据
    └── ...
```

### 格式检查

✅ 每步包含：
- `state`: {axes, features}
- `action`: {axis_id: delta}
- `frame`: step_NNNN.png

## 数据质量

### 优势

- ✅ **数量充足**：101 集 ≥ Diffusion Policy 最低需求 50 集
- ✅ **成功率高**：93%（高质量示范）
- ✅ **多样性**：3 个位置
- ✅ **格式完整**：状态 + 动作 + 图像

### 局限

- ⚠️ **只有红木块**（泛化能力受限）
- ⚠️ **固定位置**（3 个预设点）
- ⚠️ **单一光照**（未测试暗光/逆光）

## 下一步

### 方案 A：直接训练 Baseline

**目标**：验证红木块 3 位置抓取

1. 打包数据：
   ```bash
   cd /ws/tools/diffusion_grasp
   tar czf converted_episodes.tar.gz data/converted/
   ```

2. 上传云端 GPU 服务器

3. 训练 Diffusion Policy（2–4 h）

4. 真机测试（红木块 3 位置 ≥80%）

**时间**：半天

---

### 方案 B：混合训练（推荐）

**目标**：红木块 + 多物体泛化

1. **今天**：打包并训练 baseline（101 集）

2. **明天**：新采集 50 集多物体

3. **后天**：混合训练（101 + 50 = 151 集）

4. **测试**：
   - 红木块 3 位置 ≥80%
   - 新物体 ≥60%

**时间**：1.5 天

---

### 方案 C：扩展数据集

**目标**：最强泛化

1. 保留 101 集作为红木块 baseline

2. 新采集 100 集多物体示范

3. 混合训练（201 集）

**时间**：2 天（多 1 h 采集）

## 推荐执行顺序

1. **立即**：打包 `converted_episodes.tar.gz`
2. **今天晚些**：上传云端开始训练
3. **明天**：真机测试 baseline
4. **明天下午**：新采集 50 集多物体
5. **后天**：混合训练并测试泛化

## 转换脚本使用

```bash
# 已执行（101 集）
python3 scripts/convert_old_data.py \
    /ws/tools/pure_vision_grasp/data/抓取红木块序列集合 \
    data/converted

# 转换单个集（测试用）
python3 scripts/convert_old_data.py \
    <old_episode_dir> \
    <new_episode_dir> \
    --single

# Dry-run（检查不写入）
python3 scripts/convert_old_data.py <src> <dst> --dry-run
```

## 数据格式示例

### 新格式（已转换）

```json
{
  "step": 0,
  "tag": "initial",
  "timestamp": 0.0,
  "state": {
    "axes": {"1": 315, "2": 502, "3": 113, "4": 829, "5": 595, "6": 494},
    "features": {"u": 404.06, "v": 254.24, "w": 81, "s": 79.89, ...}
  },
  "action": null,
  "frame": "step_0000.png"
}
```

### 后续步（有动作）

```json
{
  "step": 1,
  "tag": "step",
  "timestamp": 0.5,
  "state": {...},
  "action": {"5": -20},
  "frame": "step_0001.png"
}
```

---

**数据已就绪，可立即打包上传训练。**
