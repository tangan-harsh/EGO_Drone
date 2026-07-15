from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    namespace = LaunchConfiguration('namespace')

    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace',
            default_value='a',
            description='Namespace for the electromagnet control node',
        ),
        Node(
            package='electromagnet_control_pkg',
            executable='electromagnet_control_node',
            name='electromagnet_control',
            namespace=namespace,
            output='screen',
            parameters=[{
                'gpio_pin': 9,
                'gpio_active_low': True,
                'pwm_chip': '/sys/class/pwm/pwmchip1',
                'pwm_channel': 0,
                'servo_min_angle_deg': 0.0,
                'servo_max_angle_deg': 180.0,
                'servo_min_pulse_ns': 500000,
                'servo_max_pulse_ns': 2500000,
                'servo_period_ns': 20000000,
                'servo_home_angle_deg': 150.0,
                'servo_pick_angle_deg': 40.0,
                'servo_step_deg': 3.0,
                'servo_step_delay_ms': 20,
                'magnet_pick_action_delay_ms': 1000,
                'magnet_place_action_delay_ms': 1000,
            }],
        )
    ])
