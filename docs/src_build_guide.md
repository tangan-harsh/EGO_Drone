# Drone Total

Drone Total 是一个 ROS2 Humble 工作区，整合了 DCL-SLAM 分布式协同建图、FAST-LIO 前端、Ego-Planner 集群规划、无人机仿真与飞控通信。

本文只说明两件事：

1. 前置软件库准备
2. 按依赖分层编译

## 1. 系统环境

- Ubuntu 22.04
- ROS2 Humble
- Livox MID-360 LiDAR
- 外部 Livox 驱动工作区：`~/ws_livox`
- 当前工作区：`~/ws_drone_total`

## 2. ROS2 Humble 安装

推荐使用 fishros 一键安装脚本安装 ROS2 Humble：

```bash
wget http://fishros.com/install -O fishros && bash fishros
```

在交互菜单中选择安装 ROS2，并选择：

- ROS2 发行版：`humble`
- 安装类型：`desktop`

安装完成后确认 ROS2 环境存在：

```bash
source /opt/ros/humble/setup.bash
ros2 --version
```

## 3. 前置软件库准备

安装 colcon、系统库和常用编译依赖：

```bash
sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions \
  ros-humble-gtsam \
  libopencv-dev \
  libeigen3-dev \
  libboost-all-dev \
  libgoogle-glog-dev \
  libarmadillo-dev \
  cmake \
  build-essential
```

安装常用 ROS 依赖：

```bash
sudo apt install -y \
  ros-humble-cv-bridge \
  ros-humble-pcl-conversions \
  ros-humble-pcl-ros \
  ros-humble-tf2 \
  ros-humble-tf2-ros \
  ros-humble-tf2-geometry-msgs \
  ros-humble-image-transport \
  ros-humble-laser-geometry \
  ros-humble-message-filters \
  ros-humble-angles
```

### PCL

本项目多个模块依赖 PCL：

- `mapping/dcl_slam`
- `mapping/dcl_fast_lio`
- `planner/plan_env`
- `planner/path_searching`
- `planner/bspline_opt`
- `uav_simulator/mockamap`
- `uav_simulator/map_generator`

PCL 按源码编译安装。先确认源码编译依赖已安装：

```bash
sudo apt install -y \
  libeigen3-dev \
  libboost-all-dev \
  libopencv-dev \
  cmake \
  build-essential
```

然后编译安装 PCL：

```bash
git clone https://github.com/PointCloudLibrary/pcl.git
cd pcl
mkdir release
cd release
cmake -DCMAKE_BUILD_TYPE=None -DCMAKE_INSTALL_PREFIX=/usr -DBUILD_GPU=ON -DBUILD_apps=ON -DBUILD_examples=ON ..
make
sudo make install
```

ROS 侧仍需要 PCL 桥接包：

```bash
sudo apt install -y ros-humble-pcl-conversions ros-humble-pcl-ros
```

### libnabo

`dcl_slam` 依赖 `libnabo`：

```text
find_package(libnabo REQUIRED)
```

注意依赖名是 `libnabo`。如果口头说成 `libnano`，这里按 `libnabo` 处理。

按源码编译安装：

```bash
mkdir -p ~/lib
cd ~/lib
git clone git://github.com/ethz-asl/libnabo.git
cd libnabo
SRC_DIR=$(pwd)
BUILD_DIR=${SRC_DIR}/build
mkdir -p ${BUILD_DIR}
cd ${BUILD_DIR}
cmake -DCMAKE_BUILD_TYPE=RelWithDebInfo ${SRC_DIR}
make
sudo make install
```

## 4. Livox 驱动准备

FAST-LIO 的 Livox CustomMsg 支持依赖 `livox_ros_driver2`。编译本工作区前，必须先编译并 source Livox 驱动工作区。

```bash
cd ~/ws_livox
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

回到本工作区后，编译前必须执行：

```bash
cd ~/ws_drone_total
source /opt/ros/humble/setup.bash
source ~/ws_livox/install/setup.bash
```

`dcl_fast_lio` 编译成功启用 Livox 支持时，会看到：

```text
-- Found livox_ros_driver2, enabling Livox support
```

如果没有这行，说明 Livox 驱动环境没有正确 source，FAST-LIO 不会启用 Livox CustomMsg 支持。

## 5. 清理旧编译产物

切换分支、改依赖或遇到奇怪 CMake 缓存问题时，建议先清理：

```bash
cd ~/ws_drone_total
rm -rf build/ install/ log/
```

不要使用 `sudo colcon build`。使用 sudo 会导致 ROS Python 环境和权限问题，例如 `No module named 'ament_package'`。

## 6. 分层编译

分层编译的目标是先构建底层消息、工具库和纯 C++ 库，再构建依赖它们的 planner、mapping、飞控和统一启动包。

每一层编译前都建议 source：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_livox/install/setup.bash
```

每一层编译后都建议 source 当前工作区：

```bash
source install/setup.bash
```

### 6.1 基础消息与工具层

```bash
colcon build --symlink-install --packages-select \
  cmake_utils \
  quadrotor_msgs \
  distributed_mapper \
  serial_comm

source install/setup.bash
```

这一层提供后续包需要的消息、CMake 工具、分布式优化库和串口基础库。

### 6.2 UAV simulator utilities 层

```bash
colcon build --symlink-install --packages-select \
  pose_utils \
  uav_utils \
  odom_visualization \
  waypoint_generator \
  multi_map_server

source install/setup.bash
```

### 6.3 仿真功能层

```bash
colcon build --symlink-install --packages-select \
  so3_control \
  so3_quadrotor_simulator \
  poscmd_2_odom \
  mockamap \
  map_generator

source install/setup.bash
```

`local_sensing` 依赖 CUDA 相关环境。如果当前机器没有配置 CUDA，可以先不编译；需要仿真深度感知时再单独处理。

### 6.4 Planner 基础层

```bash
colcon build --symlink-install --packages-select \
  traj_utils \
  plan_env \
  path_searching \
  bspline_opt

source install/setup.bash
```

### 6.5 Planner 应用层

```bash
colcon build --symlink-install --packages-select \
  ego_planner \
  control_mux_pkg \
  pid_control_ego_pkg \
  drone_detect \
  rosmsg_tcp_bridge \
  global_frame_bridge

source install/setup.bash
```

### 6.6 Mapping 层

```bash
colcon build --symlink-install --packages-select \
  dcl_slam \
  dcl_fast_lio

source install/setup.bash
```

注意检查 `dcl_fast_lio` 编译输出中是否出现：

```text
-- Found livox_ros_driver2, enabling Livox support
```

### 6.7 机载服务层

```bash
colcon build --symlink-install --packages-select \
  uart_to_stm32 \
  drone_camera \
  electromagnet_control_pkg

source install/setup.bash
```

### 6.8 终端服务层

```bash
colcon build --symlink-install --packages-select \
  global_pcd_planner \
  terminal_vision \
  mission_replay

source install/setup.bash
```

### 6.9 统一启动层

```bash
colcon build --symlink-install --packages-select total_launch

source install/setup.bash
```

## 7. 自动依赖编译方式

如果不想手动逐层编译，也可以让 colcon 自动向上构建依赖：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_livox/install/setup.bash

colcon build --symlink-install --packages-up-to \
  dcl_fast_lio \
  ego_planner \
  uart_to_stm32 \
  total_launch
```

这种方式更省事，但出错时不如分层编译容易定位。

## 8. 常见问题

### 找不到 Livox CustomMsg 支持

现象：`dcl_fast_lio` 编译输出没有：

```text
-- Found livox_ros_driver2, enabling Livox support
```

处理：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_livox/install/setup.bash
colcon build --symlink-install --packages-select dcl_fast_lio
```

### 找不到 PCL

确认 PCL 已按源码安装：

```bash
git clone https://github.com/PointCloudLibrary/pcl.git
cd pcl
mkdir release
cd release
cmake -DCMAKE_BUILD_TYPE=None -DCMAKE_INSTALL_PREFIX=/usr -DBUILD_GPU=ON -DBUILD_apps=ON -DBUILD_examples=ON ..
make
sudo make install
```

同时确认 ROS PCL 桥接包已安装：

```bash
sudo apt install -y ros-humble-pcl-conversions ros-humble-pcl-ros
```

### 找不到 libnabo

确认安装的是 `libnabo`，不是 `libnano`：

```bash
mkdir -p ~/lib
cd ~/lib
git clone git://github.com/ethz-asl/libnabo.git
cd libnabo
SRC_DIR=$(pwd)
BUILD_DIR=${SRC_DIR}/build
mkdir -p ${BUILD_DIR}
cd ${BUILD_DIR}
cmake -DCMAKE_BUILD_TYPE=RelWithDebInfo ${SRC_DIR}
make
sudo make install
```

### 不要用 sudo 编译

不要执行：

```bash
sudo colcon build
```

正确方式：

```bash
colcon build --symlink-install
```

### 清理后重编

```bash
rm -rf build/ install/ log/
source /opt/ros/humble/setup.bash
source ~/ws_livox/install/setup.bash
colcon build --symlink-install
```
