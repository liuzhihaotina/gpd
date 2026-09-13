# 代码解读索引

本目录集中存放源码、头文件和配置文件逐行解读。文档以当前仓库源码为事实依据；行号变化时，优先按函数名、类名或配置键定位。

## 主检测流程

- [`grasp_detector.h` 逐行解读](./grasp_detector.h逐行解读.md)：`GraspDetector` 公共接口、成员和依赖。
- [`grasp_detector.cpp` 逐行解读](./grasp_detector.cpp逐行解读.md)：配置加载、候选生成、过滤、分类、聚类和输出。

## 配置系统

- [`eigen_params.cfg` 逐行解读](./eigen_params.cfg逐行解读.md)：Eigen/LeNet 检测配置及参数数据流。
- [`hand_geometry.cfg` 逐行解读](./hand_geometry.cfg逐行解读.md)：夹爪宽度、深度、高度和咬入深度。
- [`config_file.h` 逐行解读](./config_file.h逐行解读.md)：配置解析器接口、模板转换和内部状态。
- [`config_file.cpp` 逐行解读](./config_file.cpp逐行解读.md)：配置文件逐行读取、清理、校验、拆分和类型转换实现。
