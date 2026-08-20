# PyTorch 神经网络训练工具

用于训练GPD抓取分类网络的工具集。

## 主要脚本

### 训练
- `train_net.py` - 标准训练脚本（HDF5数据集）
- `train_net_zarr.py` - 使用Zarr格式的训练脚本（大数据集）
- `overfit.py` - 过拟合测试（调试用）

### 数据准备
- `reshape_hdf5.py` - 调整HDF5数据集大小（内存优化版）
- `shuffle_hdf5.py` - 打乱HDF5数据集（内存优化版）
- `hdf5_to_zarr.py` - 转换HDF5到Zarr格式
- `hdf5_to_lmdb.py` - 转换HDF5到LMDB格式

### 数据加载器
- `hdf5_dataset.py` - HDF5数据集类
- `hdf5_loader.py` - HDF5数据加载器
- `zarr_loader.py` - Zarr数据加载器

### 模型转换
- `torch_to_onnx.py` - PyTorch模型转ONNX格式

### 工具
- `network.py` - 网络架构定义
- `plot_loss_stats.py` - 绘制训练损失曲线
- `multiproc.py` - 多进程工具
- `parallel_test.py` - 并行测试

## 训练流程

```bash
# 1. 生成训练数据（在GPD主目录）
cd ..
./build/generate_data cfg/generate_data.cfg

# 2. 调整数据集大小
cd pytorch
python reshape_hdf5.py path/to/train.h5 train_resized.h5 <train_offset>
python reshape_hdf5.py path/to/test.h5 test_resized.h5 <test_offset>

# 3. 打乱数据集（可选，提升训练效果）
python shuffle_hdf5.py train_resized.h5 train_shuffled.h5

# 4. 训练网络
python train_net.py train_shuffled.h5 test_resized.h5 15

# 5. 转换为ONNX
python torch_to_onnx.py model.pwf model.onnx 15

# 6. 转换为OpenVINO格式（需要OpenVINO工具）
mo --input_model model.onnx --output_dir ./openvino
```

## 数据集格式

HDF5格式包含：
- `images`: 抓取图像 (N, C, H, W)
- `labels`: 标签 (N,)

其中C为通道数（3/12/15），H和W为图像尺寸。
