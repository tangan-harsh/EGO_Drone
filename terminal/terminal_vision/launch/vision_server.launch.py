"""Launch vision_server with configurable parameters."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    namespace = LaunchConfiguration("namespace", default="a")
    conf = LaunchConfiguration("conf_threshold", default="0.95")
    enable_qr = LaunchConfiguration("enable_qr", default="true")
    model_dir = LaunchConfiguration("model_dir", default="best_openvino_model")
    input_w = LaunchConfiguration("input_width", default="640")
    input_h = LaunchConfiguration("input_height", default="640")
    device = LaunchConfiguration("device", default="CPU")
    process_hz = LaunchConfiguration("process_hz", default="15.0")
    show_display = LaunchConfiguration("show_display", default="true")
    publish_annotated = LaunchConfiguration("publish_annotated", default="true")
    annotated_jpeg_quality = LaunchConfiguration("annotated_jpeg_quality", default="80")
    camera_image_topic = "camera/image_raw/compressed"

    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value=namespace,
                              description="Drone namespace for camera topics"),
        DeclareLaunchArgument("conf_threshold", default_value=conf),
        DeclareLaunchArgument("enable_qr", default_value=enable_qr),
        DeclareLaunchArgument("model_dir", default_value=model_dir),
        DeclareLaunchArgument("input_width", default_value=input_w),
        DeclareLaunchArgument("input_height", default_value=input_h),
        DeclareLaunchArgument("device", default_value=device),
        DeclareLaunchArgument("process_hz", default_value=process_hz),
        DeclareLaunchArgument("show_display", default_value=show_display),
        DeclareLaunchArgument("publish_annotated", default_value=publish_annotated),
        DeclareLaunchArgument("annotated_jpeg_quality", default_value=annotated_jpeg_quality),

        Node(
            package="terminal_vision",
            executable="vision_server",
            name="vision_server",
            namespace=namespace,
            output="screen",
            parameters=[{
                "conf_threshold": conf,
                "enable_qr": enable_qr,
                "model_dir": model_dir,
                "input_width": input_w,
                "input_height": input_h,
                "device": device,
                "process_hz": ParameterValue(process_hz, value_type=float),
                "show_display": ParameterValue(show_display, value_type=bool),
                "publish_annotated": ParameterValue(publish_annotated, value_type=bool),
                "annotated_jpeg_quality": ParameterValue(
                    annotated_jpeg_quality, value_type=int
                ),
                "camera_image_topic": camera_image_topic,
            }],
        ),
    ])
