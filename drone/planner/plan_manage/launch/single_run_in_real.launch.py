"""
Single-drone real-flight launch file for Ego-Planner.

This launch file starts Ego-Planner, trajectory output, PID control, and command
muxing for one real drone using configurable odometry and point cloud topics.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # ==================== 参数声明 ====================
    namespace = LaunchConfiguration('namespace', default='a')
    drone_id = LaunchConfiguration('drone_id', default=0)
    odom_topic = LaunchConfiguration('odom_topic', default='Odometry')
    odom_high_topic = LaunchConfiguration('odom_high_topic', default='Odom_high_fre')
    cloud_topic = LaunchConfiguration('cloud_topic', default='cloud_registered')
    flight_type = LaunchConfiguration('flight_type', default='3')

    namespace_cmd = DeclareLaunchArgument('namespace', default_value=namespace, description='ROS namespace')
    drone_id_cmd = DeclareLaunchArgument('drone_id', default_value=drone_id, description='Drone ID')
    odom_topic_cmd = DeclareLaunchArgument('odom_topic', default_value=odom_topic, description='Odometry topic')
    odom_high_topic_cmd = DeclareLaunchArgument('odom_high_topic', default_value=odom_high_topic, description='High-frequency odometry topic')
    cloud_topic_cmd = DeclareLaunchArgument('cloud_topic', default_value=cloud_topic, description='PointCloud2 topic')
    flight_type_cmd = DeclareLaunchArgument(
        'flight_type',
        default_value=flight_type,
        description='Ego-Planner target type: 1 manual goal, 2 preset waypoints, 3 reference global path'
    )

    # ==================== 包路径查找 ====================
    ego_planner_share = get_package_share_directory('ego_planner')
    pid_control_ego_pkg_share = get_package_share_directory('pid_control_ego_pkg')
    control_mux_pkg_share = get_package_share_directory('control_mux_pkg')

    # ==================== 子系统启动文件 ====================
    advanced_param_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ego_planner_share, 'launch', 'advanced_param_to_real.launch.py')
        ),
        launch_arguments={
            'drone_id': drone_id,
            'namespace': namespace,
            'odometry_topic': odom_topic,
            'odometry_high_topic': odom_high_topic,
            'cloud_topic': cloud_topic,
            'flight_type': flight_type,
        }.items(),
    )

    traj_server_node = Node(
        package='ego_planner',
        executable='traj_server',
        name=['drone_', drone_id, '_traj_server'],
        namespace=namespace,
        output='screen',
        remappings=[
            ('position_cmd', ['drone_', drone_id, '_planning/pos_cmd_planner']),
            ('planning/bspline', ['drone_', drone_id, '_planning/bspline']),
        ],
        parameters=[{'traj_server/time_forward': 1.0}],
    )

    pid_controller_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pid_control_ego_pkg_share, 'launch', 'position_pid_controller.launch.py')
        ),
        launch_arguments={
            'namespace': namespace,
            'drone_id': drone_id,
            'odom_high_topic': odom_high_topic,
            'target_position_topic': ['drone_', drone_id, '_planning/target_position'],
            'pid_position_cmd_topic': ['drone_', drone_id, '_planning/pos_cmd_pid'],
        }.items(),
    )

    control_mux_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(control_mux_pkg_share, 'launch', 'position_cmd_mux.launch.py')
        ),
        launch_arguments={
            'namespace': namespace,
            'drone_id': drone_id,
        }.items(),
    )

    # ==================== 返回 Launch 描述 ====================
    return LaunchDescription([
        # 参数声明
        namespace_cmd,
        drone_id_cmd,
        odom_topic_cmd,
        odom_high_topic_cmd,
        cloud_topic_cmd,
        flight_type_cmd,
        # 系统启动（带延迟）
        TimerAction(period=1.0, actions=[advanced_param_include]),
        TimerAction(period=0.5, actions=[traj_server_node]),
        TimerAction(period=0.6, actions=[pid_controller_include]),
        TimerAction(period=0.7, actions=[control_mux_include]),
    ])
