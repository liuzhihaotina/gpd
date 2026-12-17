# GPD 架构理解材料

本目录保留 6 张 Archify 图，按“系统 → 数据 → 工作流 → 时序 → 模块 → 算法”阅读。

## 交付图

| 顺序 | 图 | 类型 | 回答问题 |
|---|---|---|---|
| 01 | [系统架构总览-full.html](01-系统架构总览-full.html) | architecture | 数据从相机如何到抓取输出？ |
| 02 | [数据流图-full.html](02-数据流图-full.html) | dataflow | 数据对象在哪些阶段变化？ |
| 03 | [一键抓取工作流-full.html](03-一键抓取工作流-full.html) | workflow | `run_grasp.sh` 如何执行、哪里失败？ |
| 04 | [运行时序图-full.html](04-运行时序图-full.html) | sequence | `detect_grasps` 如何调用核心模块？ |
| 05 | [模块依赖关系-full.html](05-模块依赖关系-full.html) | architecture | 修改 C++ 模块会影响哪条主链？ |
| 06 | [核心算法流程-full.html](06-核心算法流程-full.html) | workflow | PCD 如何变成最终抓取 `Hand`？ |

每张图有同名 `.json` 源文件和 `.md` 说明。HTML 支持搜索、聚焦、主题、导出和关系追踪。

## 推荐路径

1. 01：确认 ROS2、文件、GPD、输出边界。
2. 02：确认 `PointCloud2 → PCD → HandSet → Hand → CSV`。
3. 03：按脚本实际 5 步排查采集、分割、配置、检测、可视化。
4. 04：进入 C++ 函数调用，定位候选、描述子、分类、选择。
5. 05：修改 C++ 前确认调用方向和影响范围。
6. 06：调参数或排查无结果时看算法阶段和失败出口。

## 关键事实

- 相机驱动发布 `/aurora/points2`；bridge 保存过滤后的 PCD，并可保存同名 PNG。
- `segment_object.py` 只计算 workspace；`run_grasp.sh` 将它写入 cfg 两行和可视化脚本常量。
- GPD 顺序：预处理 → LocalFrame → HandSet → 有效 Hand → 描述子 → 分类 → 选择 → 可选聚类。
- `HandSet` 是多姿态集合；`Hand` 是单个抓取位姿。
- `Classifier` 后端由 CMake 编译选项决定，不是运行时三选一。
- `grasps.csv` 只有设置 `GPD_GRASP_CSV` 才生成，位姿仍在相机坐标系。

## 工具位置

Archify 工具独立放在 `/ws/tools/archify-main/`，原始压缩包为 `/ws/docs/archify-main.zip`。架构材料目录不保存 renderer 副本、旧图、备份或临时脚本。

```bash
ARCHIFY=/ws/tools/archify-main/archify/bin/archify.mjs
node "$ARCHIFY" doctor
```

## 维护

`.json` 是唯一图源；`*-full.html` 是交付快照。修改图源后执行：

```text
validate → deliver → visual-check
```

`deliver` 证明确定性 artifact 检查；`visual-check` 证明浏览器行为。两者不能互相替代。
