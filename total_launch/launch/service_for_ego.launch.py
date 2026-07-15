"""
EGO-Planner 单机服务启动文件。

该文件用于在单架无人机上统一启动感知、定位、通信、载荷和规划相关服务：

1. Livox MID360 激光雷达驱动
2. DCL-SLAM / FAST-LIO 定位建图
3. UART 到 STM32 飞控通信桥
4. 全局坐标桥
5. 相机图传与电磁铁/舵机载荷控制
6. EGO-Planner 实机规划节点

默认启动节奏：
  T+0.0s: Livox 驱动
  T+1.0s: DCL-SLAM
  T+2.0s: UART 通信桥
  T+3.0s: 全局坐标桥、相机、载荷控制
  T+3.5s: EGO-Planner

常用命令：
  source install/setup.bash
  ros2 launch total_launch service_for_ego.launch.py
  ros2 launch total_launch service_for_ego.launch.py use_rviz:=true
  ros2 launch total_launch service_for_ego.launch.py namespace:=a drone_id:=0
"""

import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.conditions import IfCondition
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # ==================== 启动参数配置 ====================
    # 无人机身份参数
    namespace = LaunchConfiguration("namespace", default="a")
    drone_id = LaunchConfiguration("drone_id", default="0")

    # SLAM 与规划输入话题参数
    cloud_topic = LaunchConfiguration('cloud_topic', default='cloud_registered')
    odom_topic = LaunchConfiguration('odom_topic', default='Odometry')
    odom_high_topic = LaunchConfiguration('odom_high_topic', default='Odom_high_fre')

    # 全局坐标参数
    use_global_frame = LaunchConfiguration('use_global_frame', default='true')

    # EGO-Planner 飞行模式参数：1 手动，2 预设点，3 参考路径
    flight_type = LaunchConfiguration('flight_type', default='3')

    # 相机图传参数
    camera_fps = LaunchConfiguration('camera_fps', default='20.0')
    camera_jpeg_quality = LaunchConfiguration('camera_jpeg_quality', default='60')

    # 根据是否启用全局坐标系，自动选择给 EGO-Planner 的输入话题
    effective_cloud_topic = PythonExpression(["'", cloud_topic, "_world' if '", use_global_frame, "'.lower() == 'true' else '", cloud_topic, "'"])
    effective_odom_topic = PythonExpression(["'", odom_topic, "_world' if '", use_global_frame, "'.lower() == 'true' else '", odom_topic, "'"])
    effective_odom_high_topic = PythonExpression(["'", odom_high_topic, "_world' if '", use_global_frame, "'.lower() == 'true' else '", odom_high_topic, "'"])

    # ==================== 参数声明 ====================
    # 无人机身份参数
    namespace_arg = DeclareLaunchArgument(
        "namespace",
        default_value=namespace,
        description="无人机命名空间"
    )
    drone_id_arg = DeclareLaunchArgument(
        "drone_id",
        default_value=drone_id,
        description="无人机编号"
    )
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="false",
        description="是否启动 RViz 可视化"
    )

    # 外部驱动路径参数
    livox_launch_path_arg = DeclareLaunchArgument(
        "livox_launch_path",
        default_value="/home/intelcup/ws_livox/src/livox_ros_driver2/launch_ROS2/msg_MID360s_launch.py",
        description="Livox 驱动 launch 文件绝对路径"
    )

    # SLAM 与规划输入话题参数
    cloud_topic_cmd = DeclareLaunchArgument(
        'cloud_topic',
        default_value=cloud_topic,
        description='PointCloud2 点云话题'
    )
    odom_topic_cmd = DeclareLaunchArgument(
        'odom_topic',
        default_value=odom_topic,
        description='里程计话题'
    )
    odom_high_topic_cmd = DeclareLaunchArgument(
        'odom_high_topic',
        default_value=odom_high_topic,
        description='高频里程计话题'
    )

    # 全局坐标参数
    use_global_frame_cmd = DeclareLaunchArgument(
        'use_global_frame',
        default_value=use_global_frame,
        description='为 true 时，将 FAST-LIO 的 camera_init 坐标系话题转换到 world 坐标系后再输入 EGO-Planner'
    )
    flight_type_cmd = DeclareLaunchArgument(
        'flight_type',
        default_value=flight_type,
        description='EGO-Planner 目标类型：1 手动，2 预设点，3 参考路径'
    )

    # 相机图传参数
    camera_fps_cmd = DeclareLaunchArgument(
        'camera_fps',
        default_value=camera_fps,
        description='相机图传帧率'
    )
    camera_jpeg_quality_cmd = DeclareLaunchArgument(
        'camera_jpeg_quality',
        default_value=camera_jpeg_quality,
        description='相机 JPEG 压缩质量，范围 1-100'
    )

    # ==================== 包路径查找 ====================
    dcl_slam_share = FindPackageShare(package="dcl_slam").find("dcl_slam")
    global_frame_bridge_share = FindPackageShare(package="global_frame_bridge").find("global_frame_bridge")
    uart_to_stm32_pkg_share = FindPackageShare(package="uart_to_stm32").find("uart_to_stm32")
    ego_planner_share = FindPackageShare(package="ego_planner").find("ego_planner")
    drone_camera_share = FindPackageShare(package="drone_camera").find("drone_camera")
    electromagnet_control_share = FindPackageShare(package="electromagnet_control_pkg").find("electromagnet_control_pkg")

    # ==================== 子系统启动文件 ====================
    # 1. Livox 驱动：立即启动，提供 MID360 原始点云
    livox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            LaunchConfiguration("livox_launch_path")
        ),
        launch_arguments={
            "namespace": namespace,
            "drone_id": drone_id,
        }.items()
    )

    # 2. DCL-SLAM：延迟 1.0 秒启动，输出点云和里程计
    dcl_slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(dcl_slam_share, "launch", "dcl_fast_lio_mid360(s).launch.py")
        ),
        launch_arguments={
            "namespace": namespace,
            "drone_id": drone_id,
            "cloud_topic": cloud_topic,
            "odom_topic": odom_topic,
            "odom_high_topic": odom_high_topic,
            "rviz": LaunchConfiguration("use_rviz"),
        }.items()
    )

    # 3. UART 到 STM32 通信桥：延迟 2.0 秒启动，向飞控发送状态/控制信息
    uart_to_stm32_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(uart_to_stm32_pkg_share, "launch", "uart_to_stm32.launch.py")
        ),
        launch_arguments={
            "namespace": namespace,
            "drone_id": drone_id,
            "odom_topic": odom_topic,
        }.items()
    )

    # 4. 全局坐标桥：将 camera_init 下的里程计和点云转换到 world 坐标系
    global_frame_bridge_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(global_frame_bridge_share, "launch", "global_frame_bridge.launch.py")
        ),
        condition=IfCondition(use_global_frame),
        launch_arguments={
            "namespace": namespace,
            "drone_id": drone_id,
        }.items()
    )

    # 5. 相机图传：默认启动，FSM 通过 camera/enable 服务控制推流
    drone_camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(drone_camera_share, "launch", "camera_streamer.launch.py")
        ),
        launch_arguments={
            "namespace": namespace,
            "fps": camera_fps,
            "jpeg_quality": camera_jpeg_quality,
        }.items(),
    )

    # 6. 电磁铁/舵机载荷控制：用于任务载荷动作
    electromagnet_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(electromagnet_control_share, "launch", "electromagnet_control.launch.py")
        ),
        launch_arguments={
            "namespace": namespace,
        }.items()
    )

    # 7. EGO-Planner：延迟 3.5 秒启动，使用前面计算出的有效输入话题
    planner_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ego_planner_share, "launch", "single_run_in_real.launch.py")
        ),
        launch_arguments={
            "namespace": namespace,
            "drone_id": drone_id,
            "cloud_topic": effective_cloud_topic,
            "odom_topic": effective_odom_topic,
            "odom_high_topic": effective_odom_high_topic,
            "flight_type": flight_type,
        }.items()
    )

    # ==================== 返回 Launch 描述 ====================
    return LaunchDescription([
        # 无人机身份参数
        use_rviz_arg,
        namespace_arg,
        drone_id_arg,

        # 外部驱动路径参数
        livox_launch_path_arg,

        # SLAM 与规划输入话题参数
        cloud_topic_cmd,
        odom_topic_cmd,
        odom_high_topic_cmd,

        # 全局坐标与飞行模式参数
        use_global_frame_cmd,
        flight_type_cmd,

        # 相机图传参数
        camera_fps_cmd,
        camera_jpeg_quality_cmd,

        # 系统启动（带延迟）
        livox_launch,  # T+0.0s
        TimerAction(period=1.0, actions=[dcl_slam_launch]),  # T+1.0s

        TimerAction(period=2.0, actions=[uart_to_stm32_launch]),  # T+2.0s

        TimerAction(period=3.0, actions=[global_frame_bridge_launch]),  # T+3.0s

        TimerAction(period=3.0, actions=[drone_camera_launch]),  # T+3.0s (camera)

        TimerAction(period=3.0, actions=[electromagnet_control_launch]),  # T+3.0s (payload)

        TimerAction(period=3.5, actions=[planner_launch]),  # T+3.5s
    ])
