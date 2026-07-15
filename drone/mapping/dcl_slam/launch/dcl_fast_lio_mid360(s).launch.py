"""
DCL-SLAM 的 FAST-LIO MID360 启动包装文件。

该文件负责统一启动 MID360 版本 FAST-LIO，并按需启动 DCL-SLAM 重定位节点：

1. 从 dcl_fast_lio 包中包含 fastlio_mid360(s).launch.py
2. 透传无人机命名空间、编号、点云话题、里程计话题和 RViz 参数
3. 从 dcl_slam 配置文件读取重定位默认开关
4. 根据 relocalization 参数决定是否启动重定位节点

常用命令：
  ros2 launch dcl_slam dcl_fast_lio_mid360(s).launch.py
  ros2 launch dcl_slam dcl_fast_lio_mid360(s).launch.py namespace:=a drone_id:=0
  ros2 launch dcl_slam dcl_fast_lio_mid360(s).launch.py rviz:=true relocalization:=false
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def read_relocalization_default(config_path):
    """读取重定位默认开关；配置缺失或格式异常时保持向后兼容，默认启用。"""
    try:
        with open(config_path, encoding='utf-8') as config_file:
            config = yaml.safe_load(config_file) or {}
        enabled = config['/**']['ros__parameters']['relocalization']['enable']
    except (OSError, KeyError, TypeError, yaml.YAMLError):
        enabled = True

    return 'true' if enabled else 'false'


def generate_launch_description():
    # ==================== 包路径查找 ====================
    dcl_fast_lio_share = get_package_share_directory('dcl_fast_lio')
    dcl_slam_share = get_package_share_directory('dcl_slam')
    config_path = os.path.join(dcl_slam_share, 'config', 'dcl_fast_lio_mid360(s).yaml')

    # ==================== 启动参数配置 ====================
    # 无人机身份参数
    namespace = LaunchConfiguration('namespace', default='a')
    drone_id = LaunchConfiguration('drone_id', default=0)

    # FAST-LIO 输出话题参数
    cloud_topic = LaunchConfiguration('cloud_topic', default='cloud_registered')
    odom_topic = LaunchConfiguration('odom_topic', default='Odometry')
    odom_high_topic = LaunchConfiguration('odom_high_topic', default='Odom_high_fre')

    # 可视化与重定位开关参数
    rviz = LaunchConfiguration('rviz', default='false')
    relocalization = LaunchConfiguration('relocalization')

    # ==================== 参数声明 ====================
    # 无人机身份参数
    namespace_arg = DeclareLaunchArgument('namespace', default_value=namespace, description='无人机命名空间')
    drone_id_arg = DeclareLaunchArgument('drone_id', default_value=drone_id, description='无人机编号')

    # FAST-LIO 输出话题参数
    cloud_topic_cmd = DeclareLaunchArgument('cloud_topic', default_value=cloud_topic, description='PointCloud2 点云话题')
    odom_topic_cmd = DeclareLaunchArgument('odom_topic', default_value=odom_topic, description='里程计话题')
    odom_high_topic_cmd = DeclareLaunchArgument('odom_high_topic', default_value=odom_high_topic, description='高频里程计话题')

    # 可视化与重定位开关参数
    rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value=rviz,
        description='是否启动 RViz 可视化'
    )
    relocalization_arg = DeclareLaunchArgument(
        'relocalization',
        default_value=read_relocalization_default(config_path),
        description='是否启动 DCL-SLAM 重定位节点'
    )

    # ==================== 子系统启动文件 ====================
    # 1. FAST-LIO MID360：由 dcl_fast_lio 包负责实际定位建图节点启动
    fastlio_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(dcl_fast_lio_share, 'launch', 'fastlio_mid360(s).launch.py')
        ),
        launch_arguments={
            'namespace': namespace,
            'drone_id': drone_id,
            'cloud_topic': cloud_topic,
            'odom_topic': odom_topic,
            'odom_high_topic': odom_high_topic,
            'rviz': rviz,
        }.items(),
    )

    # 2. DCL-SLAM 重定位节点：延迟 1.0 秒启动，确保 FAST-LIO 先完成初始化
    relocalization_node = Node(
        package='dcl_slam',
        executable='dcl_slam_relocalization_node',
        namespace=namespace,
        parameters=[config_path],
        condition=IfCondition(relocalization),
        output='screen'
    )

    # ==================== 返回 Launch 描述 ====================
    return LaunchDescription([
        # 无人机身份参数
        namespace_arg,
        drone_id_arg,

        # FAST-LIO 输出话题参数
        cloud_topic_cmd,
        odom_topic_cmd,
        odom_high_topic_cmd,

        # 可视化与重定位开关参数
        rviz_arg,
        relocalization_arg,

        # 子系统启动
        fastlio_launch,
        TimerAction(period=1.0, actions=[relocalization_node]),
    ])
