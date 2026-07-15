# Drone Total Workspace

Drone Total 是一个 ROS 2 Humble 工作区，用于无人机端、地面端和统一启动流程的协同开发。详细依赖安装和分层编译步骤请看 `src/docs/src_build_guide.md`，本文只作为项目入口。

## 源码分区

```text
src/
├── drone/        # 无人机端代码
├── terminal/     # 地面端和仿真代码
├── total_launch/ # 统一启动包
└── docs/         # 项目文档
```

### Drone

`src/drone/` 放无人机板载侧运行或直接服务于板载侧的模块：

- `mapping/`：DCL-SLAM、FAST-LIO、distributed_mapper
- `planner/`：Ego-Planner、本地规划、轨迹工具、全局坐标桥
- `uart_to_stm32/`、`serial_comm/`：飞控串口通信
- `drone_camera/`：无人机相机图传
- `electromagnet_control_pkg/`：电磁铁/舵机载荷控制
- `drone_task_interfaces/`：无人机任务相关共享消息

### Terminal

`src/terminal/` 放地面站和仿真侧模块：

- `global_pcd_planner/`：基于离线 PCD 地图的全局路径规划
- `terminal_vision/`：YOLO/QR 终端视觉识别和校验
- `mission_replay/`：任务图传记录和离线回放导出
- `uav_simulator/`：仿真、控制器、工具消息和地图生成

### Launch

`src/total_launch/` 是统一启动入口：

- `service_for_ego.launch.py`：无人机端服务，启动 Livox、SLAM、UART、坐标桥、相机、载荷控制和 EGO-Planner
- `terminal_global_planning.launch.py`：地面端服务，启动全局 PCD 规划、终端视觉、任务回放和 RViz

## 快速使用

编译前先准备 ROS 和 Livox 环境：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_livox/install/setup.bash
```

完整构建方式见 `src/docs/src_build_guide.md`。常用启动命令：

```bash
# 无人机端
ros2 launch total_launch service_for_ego.launch.py namespace:=a drone_id:=0

# 地面端
ros2 launch total_launch terminal_global_planning.launch.py

# 仿真
ros2 launch ego_planner run_in_sim.launch.py
```

## 文档索引

- `src/docs/src_build_guide.md`：依赖安装、Livox 准备、分层编译和常见问题
- `src/docs/PROJECT_ARCHITECTURE.md`：系统架构、任务流程和模块规划
- `src/docs/USAGE.md`：建图和运行使用流程

## 维护约定

- README 只保留结构、入口和文档索引。
- 构建细节统一维护在 `src/docs/src_build_guide.md`。

