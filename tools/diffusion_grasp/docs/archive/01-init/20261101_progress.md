# 进度记录

## 2026-11-01

### 完成
- ✅ 新建项目目录 `/ws/tools/diffusion_grasp/`
- ✅ 遥操作接口 `scripts/teleoperation.py`
  - 键盘控制：WASD/QE/RF/Space
  - 安全机制：包络检查、近场保护、失速检测
  - 数据格式：`steps.jsonl` + 图像序列 + 标签
- ✅ 使用文档 `docs/README.md`
- ✅ 测试脚本 `scripts/test_teleoperation.sh`

### 参考
- 已验证脚本：`/ws/tools/pure_vision_grasp/data/抓取红木块序列集合/`
- HIL 接口：`/ws/tools/pure_vision_grasp/scripts/hil_cmd.py`
- DAgger 采集：`/ws/tools/pure_vision_grasp/scripts/dagger_collect.py`

### 下一步
1. 运行 `bash scripts/test_teleoperation.sh` 验证接口
2. 采集第一条示范 `python3 scripts/teleoperation.py`
3. 采集 5–10 条基准示范（红木块，不同位置）
4. 扩展到 50 条（多物体、多光照）

## 待办

### 短期（本周）
- [ ] 测试遥操作接口（真机验证）
- [ ] 采集 50 条示范数据
- [ ] 打包数据上传云端

### 中期（下周）
- [ ] 适配 Diffusion Policy 训练脚本
- [ ] 云端 4090 训练（2–4 h）
- [ ] 本机 CPU 推理部署

### 长期（本月）
- [ ] 真机泛化测试（未见物体）
- [ ] 性能优化（量化、小模型）
- [ ] 集成到生产流程

## 技术决策

### 为什么不用 OpenVLA？
- 本机无 GPU（OpenVLA 7B 需 14GB VRAM 推理）
- 云端推理延迟 +50–100 ms
- Diffusion Policy 可 CPU 推理（2.2 Hz 够用）

### 为什么不继续几何方案？
- 泛化能力 = 0（换物体需重新标定）
- 光照敏感（红色阈值失效）
- 对称性歧义无法自动解决

### 为什么 CPU 推理可行？
- 控制频率 2.2 Hz（抓取是慢动作）
- 单次抓取 3.7 秒（vs 几何方案 2.4 秒）
- **换来任意物体泛化能力**

## 风险

| 风险 | 概率 | 影响 | 缓解 |
|---|---|---|---|
| 50 条数据不够泛化 | 中 | 高 | 先训练验证，不够再采 |
| CPU 推理太慢无法实用 | 低 | 中 | 量化/小模型/云端推理 |
| 训练后真机失败率高 | 中 | 高 | DAgger 在线纠正 |
| 示范质量不一致 | 高 | 中 | 标注失败轨迹、数据清洗 |

## 指标目标

| 指标 | 当前（几何） | 目标（Diffusion） | 验收标准 |
|---|---|---|---|
| 红木块成功率 | 100% | ≥80% | 10 次测试 |
| 未见物体成功率 | 0% | ≥60% | 新物体 5 种 × 2 次 |
| 不同光照成功率 | <50% | ≥50% | 正常/暗/逆光各 3 次 |
| 单次抓取时长 | 2.4 s | <5 s | 实测平均 |
