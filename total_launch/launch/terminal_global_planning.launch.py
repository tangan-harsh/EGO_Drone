"""
地面端全局规划与视觉服务启动文件。

该文件应在地面站电脑上运行，并配合无人机端 service_for_ego.launch.py 使用：

1. 为每架无人机启动 global_pcd_planner，全局 PCD 地图路径规划
2. 为每架无人机启动 terminal_vision，执行 YOLO/QR 视觉识别与校验
3. 可选启动 mission_replay，记录压缩图像并支持离线回放导出
4. 可选启动 RViz，加载终端全局规划可视化配置

默认启动对象：
  namespace=a, drone_id=0, planning_z=0.8
  namespace=b, drone_id=1, planning_z=0.5

常用命令：
  source install/setup.bash
  ros2 launch total_launch terminal_global_planning.launch.py
  ros2 launch total_launch terminal_global_planning.launch.py use_rviz:=false
  ros2 launch total_launch terminal_global_planning.launch.py pcd_path:=/path/to/global_map_ds.pcd
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def make_drone_launches(
    namespace,
    drone_id,
    global_pcd_planner_share,
    terminal_vision_share,
    mission_replay_share,
    pcd_path,
    resolution,
    inflation_radius,
    planning_z,
    clearing_ttl,
    voxel_resolution_z,
    corrected_map_publish_period,
    enable_mission_replay,
    show_display,
):
    # 1. 全局 PCD 规划器：根据离线地图和当前无人机 world 坐标系数据生成参考路径
    planner_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(global_pcd_planner_share, "launch", "global_pcd_planner.launch.py")
        ),
        launch_arguments={
            "namespace": namespace,
            "drone_id": drone_id,
            "pcd_path": pcd_path,
            "resolution": resolution,
            "inflation_radius": inflation_radius,
            "planning_z": planning_z,
            "enable_ray_clearing": "true",
            "clearing_ttl": clearing_ttl,
            "enable_corrected_global_pcd": "true",
            "voxel_resolution_z": voxel_resolution_z,
            "corrected_map_publish_period": corrected_map_publish_period,
            "goal_topic": "goal_with_type",
        }.items(),
    )

    # 2. 终端视觉服务：订阅无人机图传，执行目标检测、二维码识别和双重校验
    terminal_vision_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(terminal_vision_share, "launch", "terminal_vision.launch.py")
        ),
        launch_arguments={
            "namespace": namespace,
            "show_display": show_display,
        }.items(),
    )

    # 3. 任务回放记录：按命名空间保存图传数据，便于任务复盘和离线导出
    mission_replay_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(mission_replay_share, "launch", "mission_replay.launch.py")
        ),
        launch_arguments={
            "namespace": namespace,
            "save_base_dir": ["~/drone_replay_data/", namespace],
        }.items(),
        condition=IfCondition(enable_mission_replay),
    )

    # 同一架无人机的终端侧服务放入同一个 GroupAction，便于后续扩展命名空间级配置
    return [GroupAction(
        actions=[planner_launch, terminal_vision_launch, mission_replay_launch],
        scoped=True,
    )]


def generate_launch_description():
    # ==================== 启动参数配置 ====================
    # 全局地图参数
    pcd_path = LaunchConfiguration("pcd_path")

    # 可视化参数
    use_rviz = LaunchConfiguration("use_rviz")
    rviz_config = LaunchConfiguration("rviz_config")

    # 全局规划参数
    resolution = LaunchConfiguration("resolution")
    inflation_radius = LaunchConfiguration("inflation_radius")
    planning_z_a = LaunchConfiguration("planning_z_a")
    planning_z_b = LaunchConfiguration("planning_z_b")
    clearing_ttl = LaunchConfiguration("clearing_ttl")
    voxel_resolution_z = LaunchConfiguration("voxel_resolution_z")
    corrected_map_publish_period = LaunchConfiguration("corrected_map_publish_period")

    # 视觉显示与任务回放参数
    enable_mission_replay = LaunchConfiguration("enable_mission_replay")
    show_display = LaunchConfiguration("show_display")

    # ==================== 包路径查找 ====================
    global_pcd_planner_share = FindPackageShare(package="global_pcd_planner").find("global_pcd_planner")
    terminal_vision_share = FindPackageShare(package="terminal_vision").find("terminal_vision")
    mission_replay_share = FindPackageShare(package="mission_replay").find("mission_replay")
    total_launch_share = FindPackageShare(package="total_launch").find("total_launch")
    default_rviz_config = os.path.join(total_launch_share, "rviz", "terminal_global_planning.rviz")

    # ==================== 参数声明 ====================
    # 全局地图参数
    pcd_path_arg = DeclareLaunchArgument(
        "pcd_path",
        default_value="/home/isaac/ws_drone_total/maps/site_005/global_map_ds.pcd",
        description="离线全局 PCD 地图绝对路径"
    )

    # 可视化参数
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="true",
        description="是否启动地面端 RViz"
    )
    rviz_config_arg = DeclareLaunchArgument(
        "rviz_config",
        default_value=default_rviz_config,
        description="RViz 配置文件路径"
    )

    # 全局规划参数
    resolution_arg = DeclareLaunchArgument(
        "resolution",
        default_value="0.6",
        description="全局 PCD 占据栅格分辨率，单位米"
    )
    inflation_radius_arg = DeclareLaunchArgument(
        "inflation_radius",
        default_value="0.35",
        description="障碍物膨胀半径，单位米"
    )
    planning_z_a_arg = DeclareLaunchArgument(
        "planning_z_a",
        default_value="0.8",
        description="无人机 a 的全局规划固定高度，单位米"
    )
    planning_z_b_arg = DeclareLaunchArgument(
        "planning_z_b",
        default_value="0.5",
        description="无人机 b 的全局规划固定高度，单位米"
    )
    clearing_ttl_arg = DeclareLaunchArgument(
        "clearing_ttl",
        default_value="2.0",
        description="射线清除结果的保留时间，单位秒"
    )
    voxel_resolution_z_arg = DeclareLaunchArgument(
        "voxel_resolution_z",
        default_value="0.6",
        description="修正全局点云的 Z 向体素分辨率，单位米"
    )
    corrected_map_publish_period_arg = DeclareLaunchArgument(
        "corrected_map_publish_period",
        default_value="1.0",
        description="修正全局地图发布周期，单位秒"
    )

    # 视觉显示与任务回放参数
    enable_mission_replay_arg = DeclareLaunchArgument(
        "enable_mission_replay",
        default_value="true",
        description="是否启动任务图传回放记录"
    )
    show_display_arg = DeclareLaunchArgument(
        "show_display",
        default_value="true",
        description="是否显示终端视觉调试窗口"
    )

    # ==================== 子系统启动文件 ====================
    # 无人机 a 的终端侧服务
    drone_a_launches = make_drone_launches(
        "a", "0",
        global_pcd_planner_share,
        terminal_vision_share,
        mission_replay_share,
        pcd_path,
        resolution,
        inflation_radius,
        planning_z_a,
        clearing_ttl,
        voxel_resolution_z,
        corrected_map_publish_period,
        enable_mission_replay,
        show_display,
    )

    # 无人机 b 的终端侧服务
    drone_b_launches = make_drone_launches(
        "b", "1",
        global_pcd_planner_share,
        terminal_vision_share,
        mission_replay_share,
        pcd_path,
        resolution,
        inflation_radius,
        planning_z_b,
        clearing_ttl,
        voxel_resolution_z,
        corrected_map_publish_period,
        enable_mission_replay,
        show_display,
    )

    # 终端 RViz：展示全局地图、规划路径、修正点云和视觉/任务状态
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="terminal_global_planning_rviz",
        output="screen",
        condition=IfCondition(use_rviz),
        arguments=["-d", rviz_config],
    )

    # ==================== 返回 Launch 描述 ====================
    return LaunchDescription([
        # 全局地图参数
        pcd_path_arg,

        # 可视化参数
        use_rviz_arg,
        rviz_config_arg,

        # 全局规划参数
        resolution_arg,
        inflation_radius_arg,
        planning_z_a_arg,
        planning_z_b_arg,
        clearing_ttl_arg,
        voxel_resolution_z_arg,
        corrected_map_publish_period_arg,

        # 视觉显示与任务回放参数
        enable_mission_replay_arg,
        show_display_arg,

        # 系统启动
        *drone_a_launches,
        *drone_b_launches,
        rviz_node,
    ])
