# 当前会话暂停点

## D435i支线

- D435i已停止。全部采集数据、候选手眼、网格点集、脚本和报告保留。
- 机械臂已回标准home：`ID6~1=[500,600,825,110,500,300]`，夹爪张开。
- 最后一次监督high为[497,418,678,110,500,300]；用户确认夹爪相对木块前14mm、左右0mm，方向平行且安全。
- 后移14mm的high [497,457,729,122,500,300]仅完成严格IK规划，用户随后取消抓取，未执行修正、未下降、未闭爪；不能把-14mm写作通用标定。
- 现场误差与计划：`../data/d435i_current_precision_pregrasp_20261018_120845/local_high_correction_review_v1.json`；原high执行记录`../data/d435i_supervised_high_inspection_20261018_121351.json`。
- 恢复D435i前，重新核实硬件安装姿态；若支架拆装导致外参变化，不可直接使用旧手眼。所有抓取仍须每阶段先获用户确认。
- Aurora恢复后，`auto_grasp.py`采集topic已改回真实Aurora话题：`/depth_cam/depth_registered/points`与`/depth_cam/rgb/image_raw`；D435i `/camera/camera/*`不再作为Aurora默认自动抓取入口。
- `restore_standard_camera.sh`最后参数查询改为10秒超时警告，不再因旧节点参数查询失败而把已恢复的Aurora深度流报告成脚本失败。
- Aurora source/install camera_info与归档SHA256一致；D435i配置未写入。
- D435i相机安装链已查明：厂家URDF `camera_connet_joint` fixed parent=`link4`；ID2/joint5在下游，D435i不随ID2转。
- 新只读参考链：虚拟ID2=500 FK乘ID2=500候选手眼；实际ID2只用于夹爪/TCP。
- 参考链测试10/10通过；网格点ID2=500数值回归保持不变。
- D435i位置点集：P1–P6训练，P10–P12留出；P10–P12已按用户确认从前125mm改为前115mm，未重新采集，复核不是新鲜独立验证。
- 网格拟合留出仍未达到部署门槛：`position_test_passed=false`，不部署校正。
- TCP单姿态T1仅低精度诊断；两种指尖标记分别保存，不能拟合/写OFFSET。
- D435i运行配置从未部署，Aurora配置未覆盖。

## Aurora930恢复

- 已启动标准：`/home/ubuntu/ros2_ws/src/peripherals/launch/depth_camera.launch.py`。
- `CAMERA_TYPE=aurora`、ROS域100。
- 已验证Aurora进程、`/depth_cam/depth/image_raw`、`/depth_cam/depth_registered/points`、`/depth_cam/rgb/image_raw`、`/depth_cam/rgb/camera_info`。
- source/install/original archive `camera_info.yaml` SHA256均为：
  `15b374fddb09ce2ded61a0f5571016db5ea42e2f353a82e87a99483815e5c46`
- 切换记录：`../data/camera_switch_back_record_20261018.json`。
- restore脚本最后一次旧参数查询曾返回Node not found；随后实际节点、topic、depth echo、文件hash均核对通过。Aurora原配置未改。

## 下一条任务：Aurora精准抓取支线

1. 只使用Aurora原驱动、原`/ws/docs/真机/received/camera_info.yaml`和原历史流程。
2. 不读取/混用D435i handeye、D435i网格校正、D435i candidate TCP。
3. 先对Aurora木块采样和原位置/方向做只读预检。
4. 复用Aurora已验证抓取姿态/方向模型前，核对当前木块位置；不直接假设D435i最后位置仍存在。
5. 仍按分阶段确认：high -> near -> grasp -> close -> lift -> retreat -> place -> release -> home。
6. 当前D435i所有代码和数据留档，后续返回D435i时从此暂停点继续，不覆盖Aurora基线。
