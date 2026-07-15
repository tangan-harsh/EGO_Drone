"""
UART 到 STM32 桥接节点的启动文件。

该文件启动 uart_to_stm32_node，用于 ROS 2 与 STM32 飞控之间的串口通信：

1. 订阅定位里程计、规划位置指令和控制模式话题
2. 将无人机状态与控制信息通过串口发送给 STM32
3. 从 STM32 接收高度、状态等飞控侧数据
4. 使用 namespace 和 drone_id 适配单机/多机话题命名

节点内部固定参数：
  serial_port: /dev/ttyS4
  baud_rate: 921600
  log_throttle_interval: 5000 ms
  stale_timeout_s: 0.2 s
  zero_on_stale: false

常用命令：
  ros2 launch uart_to_stm32 uart_to_stm32.launch.py
  ros2 launch uart_to_stm32 uart_to_stm32.launch.py namespace:=a drone_id:=0
  ros2 launch uart_to_stm32 uart_to_stm32.launch.py odom_topic:=Odometry
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """生成 UART 到 STM32 节点的启动描述。"""
    # ==================== 启动参数配置 ====================
    # 无人机身份参数
    namespace = LaunchConfiguration('namespace', default='a')
    drone_id = LaunchConfiguration('drone_id', default='0')

    # 输入里程计话题参数
    odom_topic = LaunchConfiguration('odom_topic', default='Odometry')

    # ==================== 参数声明 ====================
    # 无人机身份参数
    namespace_arg = DeclareLaunchArgument(
        'namespace', default_value=namespace, description='无人机命名空间'
    )
    drone_id_arg = DeclareLaunchArgument(
        'drone_id', default_value=drone_id, description='无人机编号'
    )

    # 输入里程计话题参数
    odom_topic_arg = DeclareLaunchArgument(
        'odom_topic', default_value=odom_topic, description='里程计基础话题名'
    )

    # ==================== 节点启动 ====================
    # UART 通信桥节点：负责 ROS 2 话题和 STM32 串口协议之间的数据转换
    uart_to_stm32_node = Node(
        package='uart_to_stm32',
        executable='uart_to_stm32_node',
        name='uart_to_stm32',
        output='screen',
        namespace=namespace,
        # 统一映射到当前无人机的话题命名空间：
        #   Odometry     -> drone_<id>_<odom_topic>
        #   pos_cmd      -> drone_<id>_planning/pos_cmd
        #   control_mode -> drone_<id>_planning/control_mode
        remappings=[
            ('Odometry', ['drone_', drone_id, '_', odom_topic]),
            ('pos_cmd', ['drone_', drone_id, '_planning/pos_cmd']),
            ('control_mode', ['drone_', drone_id, '_planning/control_mode']),
        ],
        # 串口与安全相关参数目前在 launch 中固定配置
        parameters=[{
            'serial_port': '/dev/ttyS4',
            'baud_rate': 921600,
            'log_throttle_interval': 5000,
            'stale_timeout_s': 0.2,
            'zero_on_stale': False,
        }]
    )

    # ==================== 返回 Launch 描述 ====================
    return LaunchDescription([
        # 无人机身份参数
        namespace_arg,
        drone_id_arg,

        # 输入里程计话题参数
        odom_topic_arg,

        # 节点启动
        uart_to_stm32_node,
    ])
