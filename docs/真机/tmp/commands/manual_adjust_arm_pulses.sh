# 查询
## 查询末端 FK 位姿
ros2 service call /kinematics/get_current_pose kinematics_msgs/srv/GetRobotPose "{}"

## 查询所有舵机值
ros2 topic echo --once /controller_manager/servo_states

# 调节位姿
## 位姿1
ros2 topic pub --once /servo_controller servo_controller_msgs/msg/ServosPosition "{
  duration: 2.0,
  position_unit: pulse,
  position: [
    {id: 6, position: 508},
    {id: 5, position: 370},
    {id: 4, position: 864},
    {id: 3, position: 400},
    {id: 2, position: 504}
  ]
}"
