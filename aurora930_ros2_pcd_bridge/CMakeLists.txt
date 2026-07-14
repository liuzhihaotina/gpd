cmake_minimum_required(VERSION 3.16)
project(aurora930_ros2_pcd_bridge)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS io filters segmentation sample_consensus)
find_package(cv_bridge REQUIRED)
find_package(message_filters REQUIRED)
find_package(OpenCV REQUIRED)

include_directories(
  include
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

add_executable(pc2_to_pcd_node
  src/pc2_to_pcd_node.cpp
)
ament_target_dependencies(pc2_to_pcd_node
  rclcpp
  sensor_msgs
  pcl_conversions
  cv_bridge
  message_filters
)

target_link_libraries(pc2_to_pcd_node
  ${PCL_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

install(TARGETS pc2_to_pcd_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
