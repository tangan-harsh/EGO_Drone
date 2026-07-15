"""Launch image_collector node with configurable parameters."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    namespace = LaunchConfiguration('namespace')
    image_topic = LaunchConfiguration('image_topic')
    capture_fps = LaunchConfiguration('capture_fps')
    save_base_dir = LaunchConfiguration('save_base_dir')
    session_prefix = LaunchConfiguration('session_prefix')

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='a',
                              description='Robot namespace'),
        DeclareLaunchArgument('image_topic', default_value='camera/image_raw/compressed',
                              description='Subscribed compressed image topic'),
        DeclareLaunchArgument('capture_fps', default_value='2.0',
                              description='Capture frame rate'),
        DeclareLaunchArgument('save_base_dir',
                              default_value='/home/isaac/ws_drone_total/captured_images',
                              description='Base directory for saved sessions'),
        DeclareLaunchArgument('session_prefix', default_value='session',
                              description='Session folder prefix'),
        Node(
            package='terminal_vision',
            executable='image_collector',
            name='image_collector',
            namespace=namespace,
            output='screen',
            parameters=[{
                'image_topic': ParameterValue(image_topic, value_type=str),
                'capture_fps': ParameterValue(capture_fps, value_type=float),
                'save_base_dir': ParameterValue(save_base_dir, value_type=str),
                'session_prefix': ParameterValue(session_prefix, value_type=str),
            }],
        ),
    ])
