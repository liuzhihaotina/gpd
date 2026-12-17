# GPD 神经网络模型

GPD支持多种深度学习框架和模型格式。

## 可用模型

### OpenVINO（推荐）⚡
位置：`openvino/`

**优势：速度最快，支持Intel CPU/GPU/VPU**

包含模型：
- `fp32/` - 单精度模型（精度高）
- `fp16/` - 半精度模型（速度快）
- 单视角和双视角模型（3/12/15通道）

配置文件：`cfg/vino_params*.cfg`

### LeNet（CPU备选）
位置：`lenet/`

**优势：无需额外框架，纯Eigen实现**

适用场景：
- 没有OpenVINO环境
- 树莓派等嵌入式设备
- 快速原型验证

配置文件：`cfg/eigen_params.cfg`

## 已移除模型

### Caffe（已删除）
- 体积大（70MB）
- 需要额外依赖
- OpenVINO性能更好

如需Caffe模型，可从原始仓库下载：
```bash
git clone https://github.com/atenpas/gpd
cp -r gpd/models/caffe models/
```

## 模型选择指南

```
Intel CPU/GPU ────→ OpenVINO (fp32)
树莓派/ARM    ────→ LeNet
嵌入式设备     ────→ OpenVINO (fp16) 或 LeNet
快速测试      ────→ LeNet
```

## 通道数说明

- **15通道**：完整特征（推荐，精度最高）
- **12通道**：曲率+轴特征
- **3通道**：最小特征（速度快，精度较低）

单相机用single_view模型，双相机用two_views模型（指定视角）。
