# `CMakeLists.txt` 逐行解读

- 构建脚本：[CMakeLists.txt](../../CMakeLists.txt)
- 代码解读索引：[代码解读 README](./README.md)
- 项目文档索引：[docs/README.md](../README.md)
- 快速构建：[抓取速通指南](../抓取速通指南.md)
- 架构说明：[项目背景与架构](../项目背景与架构.md)
- 分类器接口解读：[grasp_detector.cpp 逐行解读](./grasp_detector.cpp逐行解读.md)

> 行号按当前根目录 `CMakeLists.txt` 记录。CMake 文件后续增删代码后，优先按命令、变量和目标名定位。

## 1. 文件职责

根 `CMakeLists.txt` 定义 GPD 的构建图：

```text
CMake 配置
  -> 检查 C++、PCL、OpenCV
  -> 按编译选项选择分类器后端
  -> 声明静态/共享库和可执行文件
  -> 为目标连接内部库、第三方库
  -> 重命名输出文件
  -> 安装共享库和头文件
```

它不负责运行时配置。运行时的抓取参数由 `cfg/*.cfg` 控制，分类器权重由 `models/` 提供。

典型构建：

```bash
cd /ws
mkdir -p build
cd build
cmake ..
make -j
```

常用分类器选择：

```bash
cmake ..                         # 默认 Eigen/LeNet
cmake .. -DUSE_OPENVINO=ON      # OpenVINO
cmake .. -DUSE_CAFFE=ON         # Caffe
```

## 2. CMake 基本概念

本文件反复使用四类命令：

| 命令 | 作用 |
|---|---|
| `set` | 设置变量 |
| `find_package` | 查找外部依赖并导入变量 |
| `add_library` | 声明库目标 |
| `add_executable` | 声明可执行目标 |
| `target_link_libraries` | 给目标添加链接依赖 |
| `include_directories` | 设置头文件搜索目录 |
| `add_definitions` | 添加预处理宏或编译定义 |
| `set_target_properties` | 修改目标输出属性 |
| `install` | 定义安装规则 |

`${PROJECT_NAME}` 的值来自第 2 行 `project(gpd)`，因此：

```text
${PROJECT_NAME}_grasp_detector -> gpd_grasp_detector
${PROJECT_NAME}_detect_grasps   -> gpd_detect_grasps
```

后面再通过 `OUTPUT_NAME` 把部分目标输出改成更短的名字。

## 3. 第 1～4 行：工程基本设置

### 3.1 第 1 行：最低 CMake 版本

```cmake
cmake_minimum_required(VERSION 3.8 FATAL_ERROR)
```

- 要求 CMake 版本至少为 3.8。
- 低于该版本时停止配置。
- `FATAL_ERROR` 让版本不满足成为致命错误，而不是警告。

当前文件使用 `target_link_libraries`、`configure_file`、`option` 等基础能力，3.8 可以处理这些语法。

### 3.2 第 2 行：项目名称

```cmake
project(gpd)
```

设置项目名为 `gpd`，同时初始化常见 CMake 变量：

```text
PROJECT_NAME = gpd
PROJECT_SOURCE_DIR = 仓库根目录
PROJECT_BINARY_DIR = build 目录
```

后续大量目标名通过 `${PROJECT_NAME}` 拼接，减少硬编码。

### 3.3 第 3 行：构建类型

```cmake
set(CMAKE_BUILD_TYPE Debug)
```

把默认构建类型设置为 `Debug`。

**当前源码行为注意：** 第 30 行随后手动把 `CMAKE_CXX_FLAGS` 设置为包含 `-O3`，所以名称是 `Debug`，实际优化 flags 又包含高优化级别。CMake 的 `Debug` 语义和手动 `CMAKE_CXX_FLAGS` 可能产生混合配置。

命令行显式传入 `-DCMAKE_BUILD_TYPE=Release` 时，后面的无条件 `set` 可能覆盖用户选择，取决于配置顺序和后续变量处理。

### 3.4 第 4 行：声明 C++ 标准

```cmake
set(CMAKE_CXX_STANDARD 14)
```

声明项目使用 C++14。

**当前源码行为注意：** 第 30 行 `_gpd_common_flags` 又包含 `-std=c++17`，并在第 32、35、38 行写入 `CMAKE_CXX_FLAGS`。实际编译器最终收到哪个标准选项，取决于 CMake 生成的参数顺序；当前配置存在 C++14/C++17 冲突。文档只记录现状，不修改构建脚本。

## 4. 第 6～18 行：外部依赖和搜索路径

### 4.1 第 6～7 行：Eigen include 目录

```cmake
# Eigen library
include_directories(${EIGEN3_INCLUDE_DIR})
```

- 注释说明下面是 Eigen 头文件路径。
- 把 `${EIGEN3_INCLUDE_DIR}` 加入全局头文件搜索目录。
- GPD 大量使用 Eigen 矩阵、向量和并行初始化。

**当前源码注意：** 本文件没有显式执行 `find_package(Eigen3)`。因此 `EIGEN3_INCLUDE_DIR` 是否有值依赖外部环境、父级配置或系统 CMake 变量。项目代码仍可能通过系统默认 include 路径找到 Eigen，但构建脚本没有在这里明确检查 Eigen。

第 180～181 行还使用 `${EIGEN_LIBRARIES}`，该变量同样没有在本文件中显式初始化。

相关代码：[config_file.h 逐行解读](./config_file.h逐行解读.md) 中的 Eigen 无关；抓取算法中的 Eigen 使用见 [grasp_detector.cpp 逐行解读](./grasp_detector.cpp逐行解读.md)。

### 4.2 第 9 行：PCL 区块标题

```cmake
# PCL
```

说明后续命令配置 Point Cloud Library。

### 4.3 第 10 行：查找 PCL 1.9

```cmake
find_package(PCL 1.9 REQUIRED)
```

- 查找 PCL，要求版本 1.9 或兼容版本。
- `REQUIRED` 表示找不到时停止 CMake 配置。
- 成功后通常提供：
  - `${PCL_INCLUDE_DIRS}`
  - `${PCL_LIBRARY_DIRS}`
  - `${PCL_DEFINITIONS}`
  - `${PCL_LIBRARIES}`

GPD 点云、KD 树、PCD 读取、法向和可视化均依赖 PCL。

### 4.4 第 11 行：备用 PCL 版本

```cmake
#find_package(PCL 1.8 REQUIRED)
```

注释代码，不执行。说明项目历史上可以尝试 PCL 1.8，但当前配置要求 1.9。

### 4.5 第 12 行：PCL 头文件目录

```cmake
include_directories(${PCL_INCLUDE_DIRS})
```

把 PCL 头文件目录加入全局搜索路径，使源码能够包含 `pcl/...`。

第 43 行又把 `${PCL_INCLUDE_DIRS}` 加入一次，属于重复配置，不改变最终搜索结果。

### 4.6 第 13 行：PCL 库目录

```cmake
link_directories(${PCL_LIBRARY_DIRS})
```

把 PCL 库目录加入链接器搜索路径。后续目标通过 `${PCL_LIBRARIES}` 使用具体 PCL 库。

这是目录级全局设置；现代 CMake 更推荐使用 PCL 导出的 imported targets 或给目标设置链接依赖。

### 4.7 第 14 行：PCL 编译定义

```cmake
add_definitions(${PCL_DEFINITIONS})
```

把 PCL 查找到的编译定义添加到目录内目标。具体内容由 PCL 安装决定，可能包含预处理宏或额外编译选项。

### 4.8 第 16 行：OpenCV 区块标题

```cmake
# OpenCV
```

说明后续查找 OpenCV。

### 4.9 第 17 行：查找 OpenCV

```cmake
find_package(OpenCV REQUIRED)
```

必须找到 OpenCV，否则配置失败。成功后使用：

- `${OpenCV_INCLUDE_DIRS}`：头文件目录。
- `${OpenCV_LIBRARIES}` 或 `${OpenCV_LIBS}`：库列表。

项目用 OpenCV 表示抓取描述图像，并为分类器后端提供依赖。

### 4.10 第 18 行：备用 OpenCV 搜索路径

```cmake
#find_package(OpenCV REQUIRED PATHS /usr/local NO_DEFAULT_PATH)
```

注释代码。取消注释后，CMake 只在 `/usr/local` 等指定路径中查找，不使用默认路径。适合 OpenCV 安装在非系统位置时排查版本，但当前不执行。

## 5. 第 20～40 行：编译器优化和 CPU 架构

### 5.1 第 20～28 行：历史 flags

```cmake
## Set compiler optimization flags
# set(CMAKE_CXX_FLAGS "-O3 -fopenmp -fPIC -Wno-deprecated -Wenum-compare -std=c++14")
#set(CMAKE_CXX_FLAGS "-O3 -fopenmp -fPIC -Wno-deprecated -Wenum-compare -Wno-ignored-attributes -std=c++17")
#set(CMAKE_CXX_FLAGS "-fopenmp -fPIC -Wno-deprecated -Wenum-compare -Wno-ignored-attributes -std=c++17")
# set(CMAKE_CXX_FLAGS "-O3 -fopenmp -fPIC -Wno-deprecated -Wenum-compare")
# set(CMAKE_CXX_FLAGS "-O3 -fopenmp -march=native -mfpmath=sse -funroll-loops -fPIC -Wno-deprecated -Wenum-compare") # no improvement
# set(CMAKE_CXX_FLAGS "-frename-registers -Ofast -march=native -fopenmp -fPIC -Wno-deprecated -Wenum-compare") # no improvement

#set(CMAKE_CXX_FLAGS "-fopenmp -fPIC -Wno-deprecated -Wenum-compare -Wno-ignored-attributes -std=c++17")
```

全部是注释，不执行。它们记录项目尝试过的优化组合：

- `-O3`：高等级优化。
- `-Ofast`：可能违反严格语言/浮点语义的激进优化。
- `-fopenmp`：启用 OpenMP。
- `-fPIC`：生成位置无关代码，适合共享库。
- `-march=native`：按本机 CPU 指令集优化。
- `-mtune=intel`、`-msse4.2`、`-mavx2`、`-mfma`：x86/Intel 或兼容 CPU 特性。
- `-Wno-deprecated`、`-Wenum-compare`、`-Wno-ignored-attributes`：警告相关选项。

`# no improvement` 是维护者对部分组合的实验记录，不是 CMake 指令。

### 5.2 第 29 行：架构选择说明

```cmake
# 按 CPU 架构选优化 flag: x86_64 用 Intel/SSE/AVX；ARM(aarch64, 如树莓派) 不能用这些
```

中文注释说明后续分支：

- x86 使用本机和 SSE/AVX 优化。
- ARM 不使用 x86 专属选项。

这部分是当前仓库针对树莓派部署增加的适配逻辑。

### 5.3 第 30 行：公共编译 flags

```cmake
set(_gpd_common_flags "-O3 -flto -fopenmp -fPIC -Wno-deprecated -Wenum-compare -Wno-ignored-attributes -std=c++17")
```

设置所有架构共用的 flags：

| flag | 作用 |
|---|---|
| `-O3` | 高等级优化 |
| `-flto` | 链接时优化 |
| `-fopenmp` | 启用 OpenMP |
| `-fPIC` | 位置无关代码 |
| `-Wno-deprecated` | 不报告 deprecated 警告 |
| `-Wenum-compare` | 枚举比较警告选项 |
| `-Wno-ignored-attributes` | 忽略部分属性警告 |
| `-std=c++17` | 请求 C++17 |

这里解释了第 4 行 C++14 冲突：CMake 变量写 C++14，手工 flags 又写 C++17。

`-flto` 可能增加链接资源消耗；跨平台构建时还依赖编译器和归档工具支持。

### 5.4 第 31～32 行：x86 分支

```cmake
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64|AMD64|i[3-6]86)$")
  set(CMAKE_CXX_FLAGS "${_gpd_common_flags} -march=native -mtune=intel -msse4.2 -mavx2 -mfma")
```

- 用正则判断处理器名称是否为 x86/x86_64 常见写法。
- 匹配成功时，把公共 flags 加上：
  - `-march=native`
  - `-mtune=intel`
  - `-msse4.2`
  - `-mavx2`
  - `-mfma`
- `-march=native` 可能让生成的二进制只能在具有相应指令集的机器运行。
- `-mtune=intel` 让调度优化偏向 Intel。

**部署影响：** 在不支持 AVX2/FMA 的老 x86 CPU 上，运行时可能非法指令；在 ARM 上不会进入该分支。

### 5.5 第 33～35 行：ARM 分支

```cmake
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|armv[78].*)$")
  # ARM: -mcpu=native 让编译器自动选本机 CPU 特性(含 NEON)，避开 x86 专属 -msse/-mavx/-mfma
  set(CMAKE_CXX_FLAGS "${_gpd_common_flags} -mcpu=native")
```

- 匹配 64 位 ARM、`arm64` 或 `armv7`/`armv8` 等名称。
- 使用 `-mcpu=native`，让编译器选择当前机器 CPU 特性。
- 避开 x86 的 SSE、AVX、FMA flags。
- 对树莓派有帮助，但是否支持 `-mcpu=native` 取决于编译器和目标环境。

### 5.6 第 36～38 行：未知架构分支

```cmake
else()
  # 未知架构: 只用通用优化，不加任何架构专属 flag，保证能编过
  set(CMAKE_CXX_FLAGS "${_gpd_common_flags}")
endif()
```

未知处理器名称时只使用公共 flags，不添加架构专属指令集。目标是扩大可编译范围，但不能保证所有编译器都支持公共 flags。

### 5.7 第 40 行：打印最终 flags

```cmake
message(STATUS "GPD CXX flags for ${CMAKE_SYSTEM_PROCESSOR}: ${CMAKE_CXX_FLAGS}")
```

配置阶段输出：

- CMake 识别的处理器名称。
- 最终写入 `CMAKE_CXX_FLAGS` 的内容。

排查树莓派编译问题时，应先看这行输出，确认没有误进入 x86 分支。

## 6. 第 42～43 行：项目头文件路径

```cmake
## Specify additional locations of header files
include_directories(include ${PCL_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})
```

- 把项目 `include/` 加入头文件搜索路径。
- 再次加入 PCL 目录。
- 加入 OpenCV 目录。
- 这是目录级全局设置，之后声明的库和可执行文件默认继承。

源码可以使用：

```cpp
#include <gpd/grasp_detector.h>
```

而不写仓库绝对路径。

## 7. 第 45～80 行：分类器后端选择

分类器接口在 `include/gpd/net/classifier.h`，工厂实现位于 `src/gpd/net/classifier.cpp`。CMake 通过编译宏和 `classifier_src` 选择具体实现。

### 7.1 第 45～48 行：定义三个选项

```cmake
# Classifier depends on what libraries are installed.
option(USE_OPENVINO "use classifier based on OpenVINO toolkit" OFF)
option(USE_CAFFE "use classifier based on Caffe framework" OFF)
option(USE_OPENCV "use classifier based on OpenCV framework" OFF)
```

三个布尔 CMake 选项默认都是 `OFF`：

| 选项 | 后端 | 默认 |
|---|---|---|
| `USE_OPENVINO` | OpenVINO | `OFF` |
| `USE_CAFFE` | Caffe | `OFF` |
| `USE_OPENCV` | OpenCV 分类器 | `OFF` |

这些选项影响编译期源文件，不是运行时 `.cfg` 参数。通常一次只应开启一个。

### 7.2 第 49～62 行：OpenVINO 分支

```cmake
if(USE_OPENVINO STREQUAL "ON")
  find_package(InferenceEngine 1.0)
  if (NOT InferenceEngine_FOUND)
    message(FATAL_ERROR "Please install OpenVINO https://software.intel.com/en-us/articles/OpenVINO-Install-Linux")
  endif()
  include_directories(${InferenceEngine_INCLUDE_DIRS})
  link_directories(${InferenceEngine_LIBRARY_DIRS})
  add_definitions(-DUSE_OPENVINO)
  get_filename_component(MODELS_DIR "models/openvino" ABSOLUTE)
  configure_file(include/gpd/net/openvino_classifier.h.in gpd/net/openvino_classifier.h)
  include_directories(${CMAKE_CURRENT_BINARY_DIR})
  set(classifier_src src/${PROJECT_NAME}/net/classifier.cpp src/${PROJECT_NAME}/net/openvino_classifier.cpp)
  set(classifier_dep ${InferenceEngine_LIBRARIES})
  message("Using OpenVINO")
```

逐步解释：

1. 选项为 `ON` 时进入 OpenVINO 分支。
2. 查找版本 1.0 的 `InferenceEngine`。
3. 找不到时用 `FATAL_ERROR` 中止，并打印安装提示。
4. 加入 OpenVINO 头文件目录。
5. 加入 OpenVINO 库目录。
6. 定义 `USE_OPENVINO`，让 C++ 预处理器选择 OpenVINO 头文件和逻辑。
7. 把 `models/openvino` 转成绝对路径，保存到 `MODELS_DIR`。
8. 从模板 `openvino_classifier.h.in` 生成构建目录中的 `gpd/net/openvino_classifier.h`。
9. 把当前二进制目录加入头文件搜索路径，让源码能找到生成头文件。
10. 把分类器源文件设为通用工厂加 OpenVINO 实现。
11. 把 OpenVINO 库保存到 `classifier_dep`。
12. 配置时打印 `Using OpenVINO`。

`MODELS_DIR` 当前没有在这份 CMake 文件后续显式用于 `target_compile_definitions` 或链接配置；它主要服务于生成头文件模板替换。

### 7.3 第 63～72 行：Caffe 分支

```cmake
elseif(USE_CAFFE STREQUAL "ON")
  find_package(Caffe)
  if (NOT Caffe_FOUND)
    message(FATAL_ERROR "Please install Caffe https://caffe.berkeleyvision.org/installation.html")
  endif()
  include_directories(${Caffe_INCLUDE_DIRS})
  add_definitions(${Caffe_DEFINITIONS})
  add_definitions(-DUSE_CAFFE)
  set(classifier_src src/${PROJECT_NAME}/net/classifier.cpp src/${PROJECT_NAME}/net/caffe_classifier.cpp)
  set(classifier_dep ${Caffe_LIBRARIES} ${OpenCV_LIBRARIES})
```

- OpenVINO 未开启且 Caffe 开启时进入。
- 查找 Caffe；找不到时停止配置。
- 加入 Caffe 头文件和定义。
- 定义 `USE_CAFFE`。
- 编译通用分类器工厂和 `caffe_classifier.cpp`。
- 链接 Caffe 及 OpenCV。

这里 `find_package(Caffe)` 没有写 `REQUIRED`，但后面的显式检查实现了同等的失败阻止效果。

### 7.4 第 73～74 行：OpenCV 分类器分支

```cmake
elseif(USE_OPENCV STREQUAL "ON")
  message(FATAL_ERROR "Not supported yet")
```

即使 `USE_OPENCV=ON`，也会直接配置失败。这个选项只是保留接口，目前不是可用后端。

### 7.5 第 75～80 行：默认 Eigen 分类器

```cmake
else()
  add_library(${PROJECT_NAME}_conv_layer src/${PROJECT_NAME}/net/conv_layer.cpp)
  add_library(${PROJECT_NAME}_dense_layer src/${PROJECT_NAME}/net/dense_layer.cpp)
  set(classifier_src src/${PROJECT_NAME}/net/classifier.cpp src/${PROJECT_NAME}/net/eigen_classifier.cpp)
  set(classifier_dep ${PROJECT_NAME}_conv_layer ${PROJECT_NAME}_dense_layer ${OpenCV_LIBRARIES})
endif()
```

没有开启前三个选项时：

1. 创建卷积层库 `gpd_conv_layer`。
2. 创建全连接层库 `gpd_dense_layer`。
3. 选择通用分类器工厂和 Eigen 分类器实现。
4. 让分类器链接两个网络层库和 OpenCV。

这就是默认构建为什么能使用 Eigen/LeNet。权重目录由运行时 `cfg/eigen_params.cfg` 的 `weights_file` 指定。

## 8. 第 82～92 行：可选 PCL GPU

```cmake
# Optional PCL GPU operations
option(USE_PCL_GPU "use PCL GPU for point cloud operations" OFF)
if(USE_PCL_GPU STREQUAL "ON")
  FIND_PACKAGE(CUDA)
  if (NOT CUDA_FOUND)
    message(FATAL_ERROR "Please install CUDA and compile PCL with Nvidia GPU flags http://pointclouds.org/documentation/tutorials/gpu_install.php")
  endif()
  INCLUDE(FindCUDA)
  add_definitions(-DUSE_PCL_GPU)
  message("Using the GPU with PCL")
endif()
```

逐行行为：

- 定义 `USE_PCL_GPU`，默认关闭。
- 开启时查找 CUDA。
- CUDA 不存在则停止配置。
- 包含 `FindCUDA` 模块。
- 定义 `USE_PCL_GPU`，供 C++ 条件编译。
- 打印 GPU 提示。

**源码现状注意：** 本文件没有在该分支中显式添加 CUDA 库到具体目标，也没有在这里检查 PCL 是否以 GPU 模块编译。仅打开选项不等于所有 PCL GPU 操作已经可用。

## 9. 第 94～106 行：可选数据生成

```cmake
# Optional data generation (requires OpenCV Contrib)
option(BUILD_DATA_GENERATION "build data generation (requires OpenCV Contrib for HDF5)" OFF)
if(BUILD_DATA_GENERATION STREQUAL "ON")
  add_library(${PROJECT_NAME}_data_generator src/${PROJECT_NAME}/data_generator.cpp)
  target_link_libraries(${PROJECT_NAME}_data_generator
   ${PROJECT_NAME}_grasp_detector
   ${PCL_LIBRARIES}
   ${OpenCV_LIBS})
  add_executable(${PROJECT_NAME}_generate_data src/generate_data.cpp)
  target_link_libraries(${PROJECT_NAME}_generate_data
   ${PROJECT_NAME}_data_generator)
  message("Building data generation module")
endif()
```

### 第 94～95 行：选项定义

- 数据生成需要 OpenCV Contrib 的 HDF5 支持。
- `BUILD_DATA_GENERATION` 默认关闭。

### 第 96～97 行：声明数据生成库

开启后创建：

```text
gpd_data_generator <- src/gpd/data_generator.cpp
```

### 第 98～101 行：链接数据生成库

数据生成库连接：

- `gpd_grasp_detector`
- PCL 库
- OpenCV 库

### 第 102～104 行：声明数据生成可执行文件

创建：

```text
gpd_generate_data <- src/generate_data.cpp
```

并连接 `gpd_data_generator`。

### 第 105 行：输出提示

配置阶段打印 `Building data generation module`。

**当前 CMake 顺序风险：** 这个区块位于第 109 行创建 `gpd_grasp_detector` 之前，但第 98 行已经对它调用 `target_link_libraries`。当 `BUILD_DATA_GENERATION=ON` 时，CMake 可能因目标尚未创建而报错。默认选项为 `OFF`，所以普通构建不触发该路径。

## 10. 第 108～144 行：声明库目标

### 10.1 第 108～113 行：主库和分类器库

```cmake
# Generate the shared library from the sources
add_library(${PROJECT_NAME}_grasp_detector SHARED src/${PROJECT_NAME}/grasp_detector.cpp)

add_library(${PROJECT_NAME}_classifier ${classifier_src})
target_link_libraries(${PROJECT_NAME}_classifier
                      ${classifier_dep})
```

- 创建共享库 `gpd_grasp_detector`，源文件是 `src/gpd/grasp_detector.cpp`。
- 创建分类器库 `gpd_classifier`。
- `classifier_src` 来自第 49～80 行的后端选择。
- `classifier_dep` 是对应后端依赖。

主库稍后在第 158～166 行连接分类器及其他内部库。

### 10.2 第 115～116 行：聚类和序贯重要性采样

```cmake
add_library(${PROJECT_NAME}_clustering src/${PROJECT_NAME}/clustering.cpp)
add_library(${PROJECT_NAME}_sequential_importance_sampling src/${PROJECT_NAME}/sequential_importance_sampling.cpp)
```

创建：

- `gpd_clustering`：抓取结果聚类。
- `gpd_sequential_importance_sampling`：CEM/序贯重要性采样相关流程。

### 10.3 第 118～127 行：candidate 命名空间库

```cmake
# namespace candidate
add_library(${PROJECT_NAME}_antipodal src/${PROJECT_NAME}/candidate/antipodal.cpp)
add_library(${PROJECT_NAME}_candidates_generator src/${PROJECT_NAME}/candidate/candidates_generator.cpp)
add_library(${PROJECT_NAME}_finger_hand src/${PROJECT_NAME}/candidate/finger_hand.cpp)
add_library(${PROJECT_NAME}_frame_estimator src/${PROJECT_NAME}/candidate/frame_estimator.cpp)
add_library(${PROJECT_NAME}_hand src/${PROJECT_NAME}/candidate/hand.cpp)
add_library(${PROJECT_NAME}_hand_set src/${PROJECT_NAME}/candidate/hand_set.cpp)
add_library(${PROJECT_NAME}_hand_geometry src/${PROJECT_NAME}/candidate/hand_geometry.cpp)
add_library(${PROJECT_NAME}_hand_search src/${PROJECT_NAME}/candidate/hand_search.cpp)
add_library(${PROJECT_NAME}_local_frame src/${PROJECT_NAME}/candidate/local_frame.cpp)
```

每个 `add_library` 没有显式写 `SHARED` 或 `STATIC`；其库类型由 CMake 的 `BUILD_SHARED_LIBS` 决定，通常默认是静态库：

| 目标 | 源文件 | 责任 |
|---|---|---|
| `gpd_antipodal` | `candidate/antipodal.cpp` | 对握/摩擦锥判定 |
| `gpd_candidates_generator` | `candidate/candidates_generator.cpp` | 预处理和候选生成 |
| `gpd_finger_hand` | `candidate/finger_hand.cpp` | 手指位置和碰撞判断 |
| `gpd_frame_estimator` | `candidate/frame_estimator.cpp` | 局部参考系 |
| `gpd_hand` | `candidate/hand.cpp` | 单个抓取对象 |
| `gpd_hand_set` | `candidate/hand_set.cpp` | 同一局部邻域的一组候选 |
| `gpd_hand_geometry` | `candidate/hand_geometry.cpp` | 夹爪几何配置 |
| `gpd_hand_search` | `candidate/hand_search.cpp` | 局部姿态搜索 |
| `gpd_local_frame` | `candidate/local_frame.cpp` | 局部坐标框架 |

对应配置解读：[hand_geometry.cfg 逐行解读](./hand_geometry.cfg逐行解读.md)。

### 10.4 第 129～134 行：util 命名空间库

```cmake
# namespace util
add_library(${PROJECT_NAME}_cloud src/${PROJECT_NAME}/util/cloud.cpp)
add_library(${PROJECT_NAME}_config_file src/${PROJECT_NAME}/util/config_file.cpp)
add_library(${PROJECT_NAME}_eigen_utils src/${PROJECT_NAME}/util/eigen_utils.cpp)
add_library(${PROJECT_NAME}_plot src/${PROJECT_NAME}/util/plot.cpp)
add_library(${PROJECT_NAME}_point_list src/${PROJECT_NAME}/util/point_list.cpp)
```

创建：

| 目标 | 责任 |
|---|---|
| `gpd_cloud` | 点云容器和预处理 |
| `gpd_config_file` | `.cfg` 解析 |
| `gpd_eigen_utils` | Eigen 工具 |
| `gpd_plot` | PCL 可视化 |
| `gpd_point_list` | 点列表和坐标变换 |

点云容器解读：[cloud.h 逐行解读](./cloud.h逐行解读.md)、[cloud.cpp 逐行解读](./cloud.cpp逐行解读.md)。

配置解析器解读：[config_file.h 逐行解读](./config_file.h逐行解读.md)、[config_file.cpp 逐行解读](./config_file.cpp逐行解读.md)。

### 10.5 第 136～144 行：descriptor 命名空间库

```cmake
# namespace descriptor
add_library(${PROJECT_NAME}_image_strategy src/${PROJECT_NAME}/descriptor/image_strategy.cpp)
add_library(${PROJECT_NAME}_image_1_channels_strategy src/${PROJECT_NAME}/descriptor/image_1_channels_strategy.cpp)
add_library(${PROJECT_NAME}_image_3_channels_strategy src/${PROJECT_NAME}/descriptor/image_3_channels_strategy.cpp)
add_library(${PROJECT_NAME}_image_12_channels_strategy src/${PROJECT_NAME}/descriptor/image_12_channels_strategy.cpp)
add_library(${PROJECT_NAME}_image_15_channels_strategy src/${PROJECT_NAME}/descriptor/image_15_channels_strategy.cpp)
add_library(${PROJECT_NAME}_image_geometry src/${PROJECT_NAME}/descriptor/image_geometry.cpp)

add_library(${PROJECT_NAME}_image_generator src/${PROJECT_NAME}/descriptor/image_generator.cpp)
```

创建描述子相关库：

| 目标 | 责任 |
|---|---|
| `gpd_image_strategy` | 描述子策略基类/调度 |
| `gpd_image_1_channels_strategy` | 1 通道描述子 |
| `gpd_image_3_channels_strategy` | 3 通道描述子 |
| `gpd_image_12_channels_strategy` | 12 通道描述子 |
| `gpd_image_15_channels_strategy` | 15 通道描述子 |
| `gpd_image_geometry` | 体积和图像几何 |
| `gpd_image_generator` | 从候选生成图像 |

`image_15_channels_strategy` 与 `cfg/image_geometry_15channels.cfg` 和 Eigen LeNet 15 通道权重配套。

## 11. 第 146～151 行：声明可执行文件

```cmake
## Declare C++ executables
add_executable(${PROJECT_NAME}_cem_detect_grasps src/cem_detect_grasps.cpp)
add_executable(${PROJECT_NAME}_detect_grasps src/detect_grasps.cpp)
add_executable(${PROJECT_NAME}_generate_candidates src/generate_candidates.cpp)
add_executable(${PROJECT_NAME}_label_grasps src/label_grasps.cpp)
add_executable(${PROJECT_NAME}_test_grasp_image src/tests/test_grasp_image.cpp)
```

创建 5 个可执行目标：

| CMake 目标 | 初始源文件 | 后续输出名 |
|---|---|---|
| `gpd_cem_detect_grasps` | `src/cem_detect_grasps.cpp` | `cem_detect_grasps` |
| `gpd_detect_grasps` | `src/detect_grasps.cpp` | `detect_grasps` |
| `gpd_generate_candidates` | `src/generate_candidates.cpp` | `generate_candidates` |
| `gpd_label_grasps` | `src/label_grasps.cpp` | `label_grasps` |
| `gpd_test_grasp_image` | `src/tests/test_grasp_image.cpp` | `test_grasp_image` |

注意：`generate_data` 不在这里无条件创建，只在第 96 行条件成立时创建。

## 12. 第 154～282 行：链接关系

这一大段把库目标和可执行目标连接成完整依赖图。`target_link_libraries(A B)` 表示构建 `A` 时需要链接 `B`。

### 12.1 第 155～156 行：聚类依赖

```cmake
target_link_libraries(${PROJECT_NAME}_clustering
${PROJECT_NAME}_hand)
```

`gpd_clustering` 使用 `gpd_hand` 中的抓取对象。

### 12.2 第 158～166 行：主抓取检测库依赖

```cmake
target_link_libraries(${PROJECT_NAME}_grasp_detector
  ${PROJECT_NAME}_clustering
  ${PROJECT_NAME}_image_generator
  ${PROJECT_NAME}_classifier
  ${PROJECT_NAME}_candidates_generator
  ${PROJECT_NAME}_hand_geometry
  ${PROJECT_NAME}_hand_set
  ${PROJECT_NAME}_config_file
  ${PROJECT_NAME}_plot)
```

`gpd_grasp_detector` 连接：

- 聚类。
- 描述子图像生成。
- 分类器。
- 候选生成。
- 夹爪几何。
- 候选集合。
- 配置解析。
- 绘图。

这对应 `GraspDetector` 在 `grasp_detector.cpp` 中串起的完整主流程。

### 12.3 第 168～170 行：候选生成程序依赖

```cmake
target_link_libraries(${PROJECT_NAME}_generate_candidates
  ${PROJECT_NAME}_config_file
${PROJECT_NAME}_candidates_generator)
```

`gpd_generate_candidates` 需要配置解析和候选生成。缩进不一致，但 CMake 空白不影响语义。

### 12.4 第 172～174 行：antipodal 依赖

```cmake
# Linking for libraries
target_link_libraries(${PROJECT_NAME}_antipodal
${PROJECT_NAME}_point_list)
```

`gpd_antipodal` 依赖点列表和坐标数据。

### 12.5 第 176～181 行：点云和 Eigen 工具

```cmake
target_link_libraries(${PROJECT_NAME}_cloud
  ${PROJECT_NAME}_eigen_utils
  ${PCL_LIBRARIES})

target_link_libraries(${PROJECT_NAME}_eigen_utils
${EIGEN_LIBRARIES})
```

- `gpd_cloud` 连接 Eigen 工具和 PCL。
- `gpd_eigen_utils` 连接 `${EIGEN_LIBRARIES}`。
- Eigen 主要是 header-only，但当前脚本仍保留该变量链接方式。

**当前脚本注意：** `${EIGEN_LIBRARIES}` 没有在本文件中由 `find_package(Eigen3)` 设置，通常为空并不一定导致失败；若环境依赖该变量，则需要外部提供。

### 12.6 第 183～188 行：局部框架和 Hand

```cmake
target_link_libraries(${PROJECT_NAME}_frame_estimator
  ${PROJECT_NAME}_cloud
${PROJECT_NAME}_local_frame)

target_link_libraries(${PROJECT_NAME}_hand
${PROJECT_NAME}_finger_hand)
```

- `gpd_frame_estimator` 使用点云和局部框架。
- `gpd_hand` 使用 `FingerHand` 数据。

### 12.7 第 190～199 行：HandSet 和夹爪几何

```cmake
target_link_libraries(${PROJECT_NAME}_hand_set
  ${PROJECT_NAME}_antipodal
  ${PROJECT_NAME}_config_file
  ${PROJECT_NAME}_hand
  ${PROJECT_NAME}_hand_geometry
  ${PROJECT_NAME}_local_frame
${PROJECT_NAME}_point_list)

target_link_libraries(${PROJECT_NAME}_hand_geometry
${PROJECT_NAME}_config_file)
```

- `gpd_hand_set` 连接对握、配置、单个抓取、夹爪几何、局部框架和点列表。
- `gpd_hand_geometry` 连接配置解析器，因为 `HandGeometry(filepath)` 读取 `.cfg`。

### 12.8 第 201～207 行：手爪搜索

```cmake
target_link_libraries(${PROJECT_NAME}_hand_search
  ${PROJECT_NAME}_antipodal
  ${PROJECT_NAME}_cloud
  ${PROJECT_NAME}_frame_estimator
  ${PROJECT_NAME}_hand_set
  ${PROJECT_NAME}_hand_geometry
  ${PROJECT_NAME}_plot)
```

`gpd_hand_search` 是候选搜索的组合模块，依赖：

- 对握判定。
- 点云。
- 局部参考系。
- HandSet。
- 夹爪几何。
- 可视化。

### 12.9 第 209～213 行：绘图

```cmake
target_link_libraries(${PROJECT_NAME}_plot
  ${PROJECT_NAME}_cloud
  ${PROJECT_NAME}_hand_set
  ${PROJECT_NAME}_image_geometry
${PROJECT_NAME}_local_frame)
```

`gpd_plot` 绘制点云、HandSet、图像体积和局部框架。

### 12.10 第 215～218 行：候选生成器

```cmake
target_link_libraries(${PROJECT_NAME}_candidates_generator
  ${PROJECT_NAME}_config_file
  ${PROJECT_NAME}_hand_geometry
${PROJECT_NAME}_hand_search)
```

候选生成器连接配置解析、夹爪几何和手爪搜索。

### 12.11 第 220～221 行：点列表

```cmake
target_link_libraries(${PROJECT_NAME}_point_list
${PROJECT_NAME}_eigen_utils)
```

点列表使用 Eigen 工具。

### 12.12 第 223～230 行：描述子策略

```cmake
target_link_libraries(${PROJECT_NAME}_image_strategy
  ${PROJECT_NAME}_image_geometry
  ${PROJECT_NAME}_image_1_channels_strategy
  ${PROJECT_NAME}_image_3_channels_strategy
  ${PROJECT_NAME}_image_12_channels_strategy
  ${PROJECT_NAME}_image_15_channels_strategy
  ${PROJECT_NAME}_hand_set
${OpenCV_LIBS})
```

图像策略连接：

- 图像几何。
- 四种通道策略。
- HandSet。
- OpenCV。

### 12.13 第 233～243 行：各通道策略

```cmake
target_link_libraries(${PROJECT_NAME}_image_1_channels_strategy
${PROJECT_NAME}_image_strategy)
...
target_link_libraries(${PROJECT_NAME}_image_15_channels_strategy
${PROJECT_NAME}_image_strategy)
```

1、3、12、15 通道策略都连接基础 `gpd_image_strategy`。当前写法形成策略库之间的双向/循环依赖倾向：基础策略第 223 行又列出各具体策略。静态库链接时是否需要额外顺序，取决于生成器和链接器。

### 12.14 第 245～246 行：图像几何

```cmake
target_link_libraries(${PROJECT_NAME}_image_geometry
${PROJECT_NAME}_config_file)
```

图像几何从配置文件读取 `volume_width`、`volume_depth`、`volume_height` 等参数，因此依赖配置解析器。

### 12.15 第 248～253 行：图像生成器

```cmake
target_link_libraries(${PROJECT_NAME}_image_generator
  ${PROJECT_NAME}_image_strategy
  ${PROJECT_NAME}_hand_set
  ${PROJECT_NAME}_image_strategy
  ${PROJECT_NAME}_cloud
${PROJECT_NAME}_eigen_utils)
```

图像生成器连接图像策略、HandSet、点云和 Eigen 工具。

**当前脚本注意：** `${PROJECT_NAME}_image_strategy` 在该列表中出现两次。通常不会改变最终链接结果，但属于重复依赖。

### 12.16 第 255～256 行：序贯采样

```cmake
target_link_libraries(${PROJECT_NAME}_sequential_importance_sampling
  ${PROJECT_NAME}_grasp_detector)
```

序贯重要性采样模块使用主抓取检测库。

### 12.17 第 258～263 行：图像测试程序

```cmake
target_link_libraries(${PROJECT_NAME}_test_grasp_image
  ${PROJECT_NAME}_image_generator
  ${PROJECT_NAME}_classifier
  ${PROJECT_NAME}_plot
  ${PROJECT_NAME}_candidates_generator
${PCL_LIBRARIES})
```

测试程序需要图像生成、分类、绘图、候选生成和 PCL。

### 12.18 第 265～268 行：主检测程序

```cmake
target_link_libraries(${PROJECT_NAME}_detect_grasps
  ${PROJECT_NAME}_grasp_detector
  ${PROJECT_NAME}_config_file
${PCL_LIBRARIES})
```

`detect_grasps` 入口使用主检测库、配置解析器和 PCL。入口读取 `camera_position`、加载 PCD，再调用 `GraspDetector`。

### 12.19 第 270～273 行：标注程序

```cmake
target_link_libraries(${PROJECT_NAME}_label_grasps
  ${PROJECT_NAME}_grasp_detector
  ${PROJECT_NAME}_config_file
${PCL_LIBRARIES})
```

标注程序使用主检测库、配置解析器和 PCL。

### 12.20 第 275～278 行：CEM 程序

```cmake
target_link_libraries(${PROJECT_NAME}_cem_detect_grasps
  ${PROJECT_NAME}_sequential_importance_sampling
  ${PROJECT_NAME}_config_file
  ${PCL_LIBRARIES})
```

CEM 检测程序使用序贯重要性采样、配置解析器和 PCL。

### 12.21 第 280～282 行：再次声明图像生成器依赖

```cmake
target_link_libraries(${PROJECT_NAME}_image_generator
  ${PROJECT_NAME}_hand_set
  ${PROJECT_NAME}_image_strategy)
```

这是对已经在第 248～253 行配置过的目标再次追加依赖。CMake 通常会合并两次调用的库列表；`HandSet` 和 `image_strategy` 在前一处已经存在，因此这里主要是重复声明。

## 13. 第 284～306 行：输出文件名

### 13.1 第 284～286 行：测试程序

```cmake
# Rename targets to simplify their names.
set_target_properties(${PROJECT_NAME}_test_grasp_image
  PROPERTIES OUTPUT_NAME test_grasp_image PREFIX "")
```

CMake 内部目标名仍是 `gpd_test_grasp_image`，生成文件改名为：

```text
test_grasp_image
```

`PREFIX ""` 去掉 Unix 默认的 `lib` 前缀，主要对库目标更明显；这里保持统一。

### 13.2 第 288～289 行：CEM 程序

```cmake
set_target_properties(${PROJECT_NAME}_cem_detect_grasps
  PROPERTIES OUTPUT_NAME cem_detect_grasps PREFIX "")
```

输出文件名改为 `cem_detect_grasps`。

### 13.3 第 291～292 行：主检测程序

```cmake
set_target_properties(${PROJECT_NAME}_detect_grasps
  PROPERTIES OUTPUT_NAME detect_grasps PREFIX "")
```

输出文件名改为 `detect_grasps`。这就是文档和命令中使用的：

```bash
./detect_grasps CONFIG_FILE PCD_FILE
```

### 13.4 第 294～295 行：候选生成程序

```cmake
set_target_properties(${PROJECT_NAME}_generate_candidates
  PROPERTIES OUTPUT_NAME generate_candidates PREFIX "")
```

输出文件名改为 `generate_candidates`。

### 13.5 第 297～300 行：条件数据生成程序

```cmake
if(BUILD_DATA_GENERATION STREQUAL "ON")
  set_target_properties(${PROJECT_NAME}_generate_data
    PROPERTIES OUTPUT_NAME generate_data PREFIX "")
endif()
```

只有启用数据生成时，才把 `gpd_generate_data` 输出为 `generate_data`。

### 13.6 第 302～306 行：标注程序和主共享库

```cmake
set_target_properties(${PROJECT_NAME}_label_grasps
  PROPERTIES OUTPUT_NAME label_grasps PREFIX "")

set_target_properties(${PROJECT_NAME}_grasp_detector
  PROPERTIES OUTPUT_NAME gpd)
```

- 标注程序输出为 `label_grasps`。
- 共享库内部目标名为 `gpd_grasp_detector`，输出基础名改为 `gpd`，通常生成 `libgpd.so`。

## 14. 第 309～312 行：安装规则

### 14.1 第 309～310 行：安装共享库

```cmake
# Set the location for library installation
install(TARGETS ${PROJECT_NAME}_grasp_detector DESTINATION lib)
```

安装主共享库到安装前缀下的 `lib/`：

```text
<prefix>/lib/libgpd.so
```

只安装 `gpd_grasp_detector`，其他内部静态库和可执行文件没有在这里定义安装规则。

### 14.2 第 312 行：安装头文件

```cmake
install(DIRECTORY include/gpd DESTINATION include)
```

把 `include/gpd` 目录安装到安装前缀下的 `include/`，结果通常是：

```text
<prefix>/include/gpd/...
```

这让外部项目可以包含：

```cpp
#include <gpd/grasp_detector.h>
```

**当前安装注意：** CMake 没有安装配置文件、模型、`cfg/`、`models/` 或可执行文件。安装共享库后，运行时资源仍需从源码树或其他部署路径提供。

## 15. 目标依赖总图

```text
gpd_detect_grasps
  -> gpd_grasp_detector
      -> gpd_clustering -> gpd_hand -> gpd_finger_hand
      -> gpd_image_generator
          -> gpd_image_strategy
              -> gpd_image_geometry
              -> gpd_image_*_channels_strategy
          -> gpd_hand_set
          -> gpd_cloud
      -> gpd_classifier
          -> Eigen 后端 / OpenVINO / Caffe
      -> gpd_candidates_generator
          -> gpd_hand_search
              -> gpd_antipodal
              -> gpd_frame_estimator
              -> gpd_hand_set
              -> gpd_cloud
      -> gpd_hand_geometry -> gpd_config_file
      -> gpd_plot
```

核心库之间的责任与源码主流程对应：

```text
点云 -> 候选 -> 过滤 -> 描述子 -> 分类 -> 选择/聚类
```

## 16. 三种构建模式

### 默认模式：Eigen

```bash
cmake ..
make -j
```

CMake：

- 创建 Eigen 网络层库。
- 编译 `eigen_classifier.cpp`。
- 连接 OpenCV。
- 不要求 OpenVINO 或 Caffe。

运行时通常配合：

```text
cfg/eigen_params.cfg
models/lenet/15channels/params/
```

### OpenVINO 模式

```bash
cmake .. -DUSE_OPENVINO=ON
make -j
```

前提：

- 安装可被 CMake 找到的 OpenVINO InferenceEngine。
- 生成 OpenVINO 分类器头文件。
- 提供 OpenVINO 模型和权重。

### Caffe 模式

```bash
cmake .. -DUSE_CAFFE=ON
make -j
```

前提：

- 安装可被 CMake 找到的 Caffe。
- 提供 Caffe 模型和权重。
- OpenCV 依赖仍然存在。

### 不可用模式：OpenCV 分类器

```bash
cmake .. -DUSE_OPENCV=ON
```

当前直接失败，源码打印 `Not supported yet`。

## 17. 当前脚本风险清单

### 构建语义

- 第 3 行固定 `Debug`，第 30 行使用 `-O3`，构建类型和优化级别语义混合。
- 第 4 行声明 C++14，第 30 行手工写 C++17，标准版本冲突。
- 全局修改 `CMAKE_CXX_FLAGS`，可能覆盖用户 flags，也不区分 Debug/Release。
- 使用 `-march=native`、AVX2、FMA，生成物可能无法跨机器运行。
- `-flto` 依赖工具链完整支持，可能增加链接复杂度。

### 依赖发现

- 没有显式 `find_package(Eigen3)`，但使用 `${EIGEN3_INCLUDE_DIR}` 和 `${EIGEN_LIBRARIES}`。
- PCL 头文件目录被加入两次。
- 同时使用 `${OpenCV_LIBRARIES}` 和 `${OpenCV_LIBS}`，依赖 FindOpenCV 模块提供兼容变量。
- CUDA 分支没有把 CUDA 库显式连接到具体目标。

### 目标图

- `BUILD_DATA_GENERATION=ON` 时，数据生成区块在 `gpd_grasp_detector` 声明前调用 `target_link_libraries`。
- `gpd_image_generator` 重复连接 `gpd_image_strategy`。
- 图像策略基础库和具体策略库存在相互依赖倾向。
- 许多库没有显式声明 `PUBLIC`、`PRIVATE`、`INTERFACE` 传播范围。

### 安装和部署

- 只安装主共享库和头文件。
- 不安装可执行文件。
- 不安装 `cfg/`、`models/` 或其他运行时资源。
- OpenVINO 生成头文件在构建目录中，安装规则没有单独安装它。

本文解释当前构建脚本，不修改 `CMakeLists.txt`。
