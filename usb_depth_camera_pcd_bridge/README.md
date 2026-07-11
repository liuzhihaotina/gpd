# USB Depth Camera PCD Bridge

这是一个给你的 USB 深度相机准备的小仓库，用来先把“相机取流 -> 点云 -> PCD 文件”这条链路打通。

## 当前状态

- 已提供一个可编译的最小工程骨架
- 默认使用 `MockCameraAdapter` 生成一帧模拟点云
- 可以把点云导出为 ASCII PCD
- 后续你只需要把 `UsbCameraAdapterStub` 替换成你的相机 SDK 实现

## 目录说明

- `include/point_cloud.h`：最小点云结构
- `include/camera_adapter.h`：相机适配器接口
- `src/mock_camera_adapter.cpp`：模拟点云源，方便先跑通
- `src/pcd_writer.cpp`：保存 PCD 文件
- `src/main.cpp`：程序入口
- `src/usb_camera_adapter_stub.cpp`：真实相机适配器占位文件

## 构建

```bash
cd /ws/usb_depth_camera_pcd_bridge
mkdir -p build
cd build
cmake ..
cmake --build . -j
```

## 运行

生成一个模拟点云：

```bash
./camera_capture output/mock_capture.pcd
```

如果不传参数，默认输出到：

```text
output/mock_capture.pcd
```

## 下一步你需要提供给我的信息

为了把这个仓库改成真正接你的 USB 深度相机，请尽量告诉我：

1. 相机品牌和型号
2. SDK 名称或安装方式
3. SDK 输出的是：
   - 深度图
   - 点云
   - 还是 RGB-D 帧
4. 点云坐标单位是毫米还是米
5. 是否需要彩色对齐
6. 运行平台：Ubuntu / Windows / 树莓派 / 其他
7. 你希望最终输出：
   - PCD 文件
   - ROS topic
   - 还是直接给 GPD 的内存点云

## 推荐的使用流程

1. 先用模拟点云验证工程可运行
2. 再把你的相机 SDK 接进 `UsbCameraAdapterStub`
3. 让程序输出真实 PCD
4. 再把这个 PCD 喂给 GPD

