cmake_minimum_required(VERSION 3.16)
project(usb_depth_camera_pcd_bridge LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_executable(camera_capture
    src/main.cpp
    src/mock_camera_adapter.cpp
    src/pcd_writer.cpp
    src/usb_camera_adapter_stub.cpp
)

target_include_directories(camera_capture PRIVATE include)

if (MSVC)
  target_compile_options(camera_capture PRIVATE /W4)
else()
  target_compile_options(camera_capture PRIVATE -Wall -Wextra -Wpedantic)
endif()
