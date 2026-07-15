"""
Launch the standalone VisionPIDController test node.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    namespace = LaunchConfiguration('namespace', default='a')

    namespace_arg = DeclareLaunchArgument(
        'namespace',
        default_value=namespace,
        description='Namespace for the drone'
    )

    vision_pid_test_node = Node(
        package='pid_control_ego_pkg',
        executable='vision_pid_test_node',
        name='vision_pid_test',
        namespace=namespace,
        output='screen',
    )

    return LaunchDescription([
        namespace_arg,
        vision_pid_test_node,
    ])
