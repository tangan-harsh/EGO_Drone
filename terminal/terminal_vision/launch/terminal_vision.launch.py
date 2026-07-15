"""Launch all terminal_vision nodes: vision_server + dual_validator (+ optional image_collector)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare

import os


def generate_launch_description():
    namespace = LaunchConfiguration("namespace", default="a")
    enable_image_collector = LaunchConfiguration("enable_image_collector", default="false")
    process_hz = LaunchConfiguration("process_hz", default="15.0")
    show_display = LaunchConfiguration("show_display", default="false")
    publish_annotated = LaunchConfiguration("publish_annotated", default="true")

    pkg_share = FindPackageShare(package="terminal_vision").find("terminal_vision")

    vision_server_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, "launch", "vision_server.launch.py")
        ),
        launch_arguments={
            "namespace": namespace,
            "process_hz": process_hz,
            "show_display": show_display,
            "publish_annotated": publish_annotated,
        }.items(),
    )

    dual_validator_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, "launch", "dual_validator.launch.py")
        ),
        launch_arguments={
            "namespace": namespace,
        }.items(),
    )

    image_collector_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, "launch", "image_collector.launch.py")
        ),
        condition=IfCondition(enable_image_collector),
        launch_arguments={
            "namespace": namespace,
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value=namespace,
                              description="Drone namespace for camera topics"),
        DeclareLaunchArgument("enable_image_collector", default_value=enable_image_collector,
                              description="Enable image collection node"),
        DeclareLaunchArgument("process_hz", default_value=process_hz,
                              description="Vision processing rate"),
        DeclareLaunchArgument("show_display", default_value=show_display,
                              description="Show OpenCV preview window"),
        DeclareLaunchArgument("publish_annotated", default_value=publish_annotated,
                              description="Publish annotated compressed images"),
        vision_server_launch,
        dual_validator_launch,
        image_collector_launch,
    ])
