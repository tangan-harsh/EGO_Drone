"""
FAST-LIO MID-360(s) launch file.

This launch file starts the dcl_fast_lio mapping node with MID-360(s) parameters,
topic remappings, and optional RViz visualization.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # ==================== 参数声明 ====================
    namespace = LaunchConfiguration('namespace', default='a')
    drone_id = LaunchConfiguration('drone_id', default='0')
    cloud_topic = LaunchConfiguration('cloud_topic', default='cloud_registered')
    odom_topic = LaunchConfiguration('odom_topic', default='Odometry')
    odom_high_topic = LaunchConfiguration('odom_high_topic', default='Odom_high_fre')
    rviz = LaunchConfiguration('rviz', default='false')

    namespace_arg = DeclareLaunchArgument('namespace', default_value=namespace, description='Namespace')
    drone_id_arg = DeclareLaunchArgument('drone_id', default_value=drone_id, description='Drone ID')
    cloud_topic_cmd = DeclareLaunchArgument('cloud_topic', default_value=cloud_topic, description='PointCloud2 topic')
    odom_topic_cmd = DeclareLaunchArgument('odom_topic', default_value=odom_topic, description='Odometry topic')
    odom_high_topic_cmd = DeclareLaunchArgument('odom_high_topic', default_value=odom_high_topic, description='High-frequency odometry topic')
    rviz_arg = DeclareLaunchArgument('rviz', default_value=rviz, description='Launch RViz')

    # ==================== 包路径查找 ====================
    dcl_slam_dir = get_package_share_directory('dcl_slam')
    config_path = os.path.join(dcl_slam_dir, 'config', 'dcl_fast_lio_mid360(s).yaml')
    rviz_path = os.path.join(dcl_slam_dir, 'config', 'dcl_fast_lio_mid360(s).rviz')

    # ==================== 节点启动 ====================
    fastlio_node = Node(
        package='dcl_fast_lio',
        executable='fastlio_mapping',
        namespace=namespace,
        parameters=[config_path],
        remappings=[
            ('cloud_registered', ['drone_', drone_id, '_', cloud_topic]),
            ('cloud_registered_body', ['drone_', drone_id, '_cloud_registered_body']),
            ('Odometry', ['drone_', drone_id, '_', odom_topic]),
            ('livox/lidar', ['drone_', drone_id, '_livox/lidar']),
            ('livox/imu', ['drone_', drone_id, '_livox/imu']),
            ('Odom_high_fre', ['drone_', drone_id, '_', odom_high_topic]),
        ],
        output='screen',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_path],
        condition=IfCondition(rviz),
    )

    # ==================== 返回 Launch 描述 ====================
    return LaunchDescription([
        # 参数声明
        namespace_arg,
        drone_id_arg,
        cloud_topic_cmd,
        odom_topic_cmd,
        odom_high_topic_cmd,
        rviz_arg,
        # 节点启动
        fastlio_node,
        rviz_node,
    ])
