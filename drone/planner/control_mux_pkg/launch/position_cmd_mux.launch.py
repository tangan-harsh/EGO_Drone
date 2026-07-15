"""
Position command mux launch file.

This launch file starts the control mux node that selects between planner and
PID position commands for one drone.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    # ==================== 参数声明 ====================
    namespace = LaunchConfiguration('namespace', default='a')
    drone_id = LaunchConfiguration('drone_id', default='0')

    namespace_arg = DeclareLaunchArgument(
        'namespace',
        default_value=namespace,
        description='Namespace for the drone'
    )
    drone_id_arg = DeclareLaunchArgument('drone_id', default_value=drone_id, description='Drone ID')

    # ==================== 节点启动 ====================
    position_cmd_mux_node = Node(
        package='control_mux_pkg',
        executable='position_cmd_mux_node',
        name=['drone_', drone_id, '_control_mux'],
        namespace=namespace,
        output='screen',
        remappings=[
            ('planner_cmd', ['drone_', drone_id, '_planning/pos_cmd_planner']),
            ('pid_cmd', ['drone_', drone_id, '_planning/pos_cmd_pid']),
            ('control_mode', ['drone_', drone_id, '_planning/control_mode']),
            ('vision_pos_cmd', ['drone_', drone_id, '_planning/vision_pos_cmd']),
            ('position_cmd_out', ['drone_', drone_id, '_planning/pos_cmd']),
        ],
    )

    # ==================== 返回 Launch 描述 ====================
    return LaunchDescription([
        # 参数声明
        namespace_arg,
        drone_id_arg,
        # 节点启动
        position_cmd_mux_node,
    ])
