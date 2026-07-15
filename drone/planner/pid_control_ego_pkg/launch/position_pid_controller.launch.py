"""
PID controller launch file for Ego-Planner real-flight control.

This launch file starts the planner-side position PID controller and exposes
the high-frequency odometry, target, and output topic remappings.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    # ==================== 参数声明 ====================
    namespace = LaunchConfiguration('namespace', default='a')
    drone_id = LaunchConfiguration('drone_id', default='0')
    odom_high_topic = LaunchConfiguration('odom_high_topic', default='Odom_high_fre')
    target_position_topic = LaunchConfiguration(
        'target_position_topic',
        default=['drone_', drone_id, '_planning/target_position']
    )
    pid_position_cmd_topic = LaunchConfiguration(
        'pid_position_cmd_topic',
        default=['drone_', drone_id, '_planning/pos_cmd_pid']
    )

    namespace_arg = DeclareLaunchArgument(
        'namespace',
        default_value=namespace,
        description='Namespace for the drone'
    )
    drone_id_arg = DeclareLaunchArgument('drone_id', default_value=drone_id, description='Drone ID')
    odom_high_topic_arg = DeclareLaunchArgument('odom_high_topic', default_value=odom_high_topic, description='High-frequency odometry topic')
    target_position_topic_arg = DeclareLaunchArgument('target_position_topic', default_value=target_position_topic, description='Target position topic')
    pid_position_cmd_topic_arg = DeclareLaunchArgument('pid_position_cmd_topic', default_value=pid_position_cmd_topic, description='PID position command topic')

    # ==================== 节点启动 ====================
    position_pid_controller_node = Node(
        package='pid_control_ego_pkg',
        executable='position_pid_controller',
        name=['drone_', drone_id, '_pid_controller'],
        output='screen',
        namespace=namespace,
        remappings=[
            ('target_position', target_position_topic),
            ('pid_position_cmd', pid_position_cmd_topic),
            ('odom', ['drone_', drone_id, '_', odom_high_topic]),
        ],
        parameters=[{
            'control_frequency': 50.0,
            'position_tolerance': 6.0,
            'kp_xy': 0.8,
            'ki_xy': 0.0,
            'kd_xy': 0.2,
            'kp_z': 0.8,
            'ki_z': 0.0,
            'kd_z': 0.15,
            'kp_yaw': 0.5,
            'ki_yaw': 0.0,
            'kd_yaw': 0.2,
            'max_linear_velocity': 33.0,
            'max_vertical_velocity': 30.0,
        }],
    )

    # ==================== 返回 Launch 描述 ====================
    return LaunchDescription([
        # 参数声明
        namespace_arg,
        drone_id_arg,
        odom_high_topic_arg,
        target_position_topic_arg,
        pid_position_cmd_topic_arg,
        # 节点启动
        position_pid_controller_node,
    ])
