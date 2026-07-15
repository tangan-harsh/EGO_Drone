"""Launch dual_validator."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    namespace = LaunchConfiguration("namespace", default="a")
    goods_yaml = LaunchConfiguration("goods_location_yaml", default="config/goods_location.yaml")
    timeout = LaunchConfiguration("qr_match_timeout", default="5.0")

    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value=namespace,
                              description="Drone namespace"),
        DeclareLaunchArgument("goods_location_yaml", default_value=goods_yaml),
        DeclareLaunchArgument("qr_match_timeout", default_value=timeout),

        Node(
            package="terminal_vision",
            executable="dual_validator",
            name="dual_validator",
            namespace=namespace,
            output="screen",
            parameters=[{
                "goods_location_yaml": goods_yaml,
                "qr_match_timeout": timeout,
            }],
        ),
    ])
