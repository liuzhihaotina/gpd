# USB 深度相机通用桥接模板

这是一个**通用的C++桥接项目模板**，用于将任意USB深度相机的点云保存为PCD文件。

## 与Aurora930桥接的区别

- `aurora930_ros2_pcd_bridge/` - **ROS2专用**，订阅ROS话题，实际使用
- `usb_depth_camera_pcd_bridge/` - **通用模板**，最小依赖，供参考

## 使用场景

当你需要接入**非ROS**相机或**自定义相机SDK**时，可以复用此模板：

1. 替换 `src/UsbCameraAdapterStub.cpp` 中的Mock实现
2. 接入你的相机SDK（OpenNI、RealSense SDK等）
3. 编译并运行独立程序

## 编译

```bash
mkdir build && cd build
cmake ..
make
./usb_depth_camera_pcd_bridge
```

默认生成Mock点云，实际使用时需替换Adapter实现。

## 推荐方案

**如果相机有ROS2驱动**，优先使用 `aurora930_ros2_pcd_bridge/` 的方式（订阅话题）。
本模板仅作为无ROS环境的备选方案。
