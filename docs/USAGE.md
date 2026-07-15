# Drone Total 使用说明

## 1. 建立地图

### 1.1 配置参数

建图使用 `dcl_fast_lio_mid360(s).yaml`（`src/drone/mapping/dcl_slam/config/`）。

需要确认/修改的参数：

```yaml
# 地图保存路径（相对于工作空间根目录）
save_directory: "maps/site_001"

# 建图后端 — 设为 true
mapping_backend:
  enable: true

# 重定位 — 建图时关掉
relocalization:
  enable: false                        # 如果没有这段，不需要加

# FAST-LIO 前端 PCD 保存
pcd_save:
  pcd_save_en: true
  interval: 100                        # 每 100 帧保存一个分块文件
```

`interval` 控制 PCD 分块保存频率：

| 值 | 行为 |
|---|------|
| `-1` | 所有帧合并到内存，建图结束时一次性写入。内存占用大，中途崩溃数据全丢 |
| `> 0`（如 `100`） | 每积累 N 帧就写入 `pcd_chunks/scans_N.pcd`，清空缓存再继续。推荐 `100`，避免内存爆炸，中断后可恢复已保存的分块 |
```

> 如果要建第二张地图，把 `save_directory` 改成新名字（如 `maps/site_002`），已有的 `site_001` 不会被覆盖。

### 1.2 启动建图

启动 Livox 驱动 + FAST-LIO 前端 + DCL-SLAM 建图后端：

```bash
# 确保已 source
source /opt/ros/humble/setup.bash
source ~/ws_livox/install/setup.bash
source ~/ws_drone_total/install/setup.bash

# 启动完整系统（Livox + SLAM + 飞控）
ros2 launch total_launch service_for_ego.launch.py use_rviz:=true
```

无人机在环境中飞行后，地图数据会自动保存到 `maps/site_001/`，目录结构如下：

```
maps/site_001/
  map_origin.yaml           # 地图元信息
  keyframes_raw.csv         # 关键帧位姿（建图原始）
  keyframes_optimized.csv   # 关键帧位姿（全局优化后）
  keyframes/                # 每帧点云 000000.pcd ...
  descriptors/              # 描述子 + index.csv（用于回环检测和重定位）
  pcd_chunks/               # FAST-LIO 前端保存的原始点云块
  submaps/                  # 子地图（离线工具生成）
  global_map_raw.pcd        # 合并的完整点云（离线工具生成）
  global_map_ds.pcd         # 降采样全局地图（给规划器用）
```

**注意：** 当前 MID-360 启动文件只启动了 FAST-LIO 前端（`fastlio_mapping`）。如果需要 DCL-SLAM 后端保存 keyframe 和描述子，还需要在 launch 文件里加上 `dcl_slam_node` 节点。如果只需要 PCD 点云用于后续处理，前端的 `pcd_save` 已经足够。

### 1.3 生成全局地图（离线）

建图结束后，用离线工具生成降采样全局地图：

```bash
# 可选参数：子地图半窗口大小（默认 5）、降采样分辨率（默认 0.2m）
ros2 run dcl_slam dcl_slam_generate_map_package /home/isaac/ws_drone_total/maps/site_001 5 0.2
```

生成后会得到 `global_map_ds.pcd`（给规划器用）和 `global_map_raw.pcd`（完整点云）。

### 1.4 建第二张地图

只需改一个参数 `save_directory`，然后重复以上步骤：

```yaml
# 只需要改 YAML 里这行
save_directory: "maps/site_002"
```

## 2. 图像收集

终端侧收集无人机摄像头画面，用于训练数据采集或场景记录。

### 2.1 前置条件

- 无人机侧 `camera_streamer` 已启动（`service_for_ego.launch.py` 会自动启动）
- 摄像头服务已开启：`ros2 service call /camera/enable std_srvs/srv/SetBool "{data: true}"`
- 终端侧已 `source install/setup.bash`

### 2.2 启动图像收集

```bash
# 独立启动
ros2 launch terminal_vision image_collector.launch.py namespace:=a

# 或跟随 vision_server 一起启动
ros2 launch terminal_vision terminal_vision.launch.py namespace:=a enable_image_collector:=true
```

启动参数：

| 参数 | 默认值 | 说明 |
|---|---|---|
| `namespace` | `a` | 无人机命名空间 |
| `image_topic` | `camera/image_raw/compressed` | 订阅的压缩图像话题 |
| `capture_fps` | `2.0` | 保存帧率 |
| `save_base_dir` | `~/ws_drone_total/captured_images` | 会话目录的父路径 |
| `session_prefix` | `session` | 会话文件夹名前缀 |

### 2.3 控制收集

节点启动后默认 **不保存**，通过 Trigger 服务控制：

```bash
# 开始保存
ros2 service call /a/start_capture std_srvs/srv/Trigger

# 停止保存
ros2 service call /a/stop_capture std_srvs/srv/Trigger
```

### 2.4 文件结构

每启动一次 image_collector 节点，创建一个新的会话目录：

```
captured_images/
  session_20260524_183551/
    image_20260524_183552_123456.jpg
    image_20260524_183553_234567.jpg
    ...
  session_20260525_090000/
    ...
```

文件名包含精确时间戳，保证唯一。

## 3. 视觉检测 (YOLO + QR)

### 3.1 启动视觉管线

```bash
# 终端侧：启动 vision_server + dual_validator
ros2 launch terminal_vision terminal_vision.launch.py namespace:=a

# 或分别启动
ros2 launch terminal_vision vision_server.launch.py namespace:=a
ros2 launch terminal_vision dual_validator.launch.py namespace:=a
```

vision_server 参数：

| 参数 | 默认值 | 说明 |
|---|---|---|
| `namespace` | `a` | 无人机命名空间 |
| `model_dir` | `best_openvino_model` | OpenVINO IR 模型目录 |
| `device` | `CPU` | 推理设备 (CPU/GPU) |
| `conf_threshold` | `0.3` | YOLO 置信度阈值 |
| `input_width` / `input_height` | `640` | YOLO 输入尺寸 |
| `enable_qr` | `true` | 启用 QR 码检测 |
| `show_display` | `true` | 显示 OpenCV 检测窗口 |

dual_validator 参数：

| 参数 | 默认值 | 说明 |
|---|---|---|
| `goods_location_yaml` | `config/goods_location.yaml` | 货物数据库路径 |
| `qr_match_timeout` | `5.0` | 超时时间 (秒) |

### 3.2 话题数据流

```
camera/image_raw/compressed  →  vision_server  →  vision/result (VisionDetectResult)
                                vision_server  →  yolo/detections (MarkerArray, RViz)
                                dual_validator →  dual_validator/verified (Bool)
```

