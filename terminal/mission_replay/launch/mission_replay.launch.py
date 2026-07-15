"""Launch terminal-side mission replay recording."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    namespace = LaunchConfiguration("namespace")
    image_topic = LaunchConfiguration("image_topic")
    annotated_image_topic = LaunchConfiguration("annotated_image_topic")
    save_base_dir = LaunchConfiguration("save_base_dir")
    raw_queue_size = LaunchConfiguration("raw_queue_size")
    annotated_queue_size = LaunchConfiguration("annotated_queue_size")

    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="a"),
        DeclareLaunchArgument(
            "image_topic", default_value="camera/image_raw/compressed"
        ),
        DeclareLaunchArgument(
            "annotated_image_topic", default_value="vision/image_annotated/compressed"
        ),
        DeclareLaunchArgument("save_base_dir", default_value="~/drone_replay_data"),
        DeclareLaunchArgument("raw_queue_size", default_value="30"),
        DeclareLaunchArgument("annotated_queue_size", default_value="15"),
        Node(
            package="mission_replay",
            executable="mission_replay_recorder",
            name="mission_replay_recorder",
            namespace=namespace,
            output="screen",
            parameters=[{
                "image_topic": image_topic,
                "annotated_image_topic": annotated_image_topic,
                "save_base_dir": save_base_dir,
                "raw_queue_size": ParameterValue(raw_queue_size, value_type=int),
                "annotated_queue_size": ParameterValue(
                    annotated_queue_size, value_type=int
                ),
            }],
        ),
    ])
