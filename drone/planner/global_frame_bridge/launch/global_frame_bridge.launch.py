"""
全局坐标桥节点启动文件。

该文件启动 global_frame_bridge_node，用于把 FAST-LIO / DCL-SLAM 输出的局部坐标数据转换到全局 world 坐标系：

1. 订阅局部里程计、高频里程计、点云和路径话题
2. 订阅 DCL-SLAM 重定位输出，建立 camera_init 到 world 的转换关系
3. 发布 world 坐标系下的里程计、高频里程计、点云和路径
4. 按需锁定转换关系，或使用手动配置的静态转换

常用命令：
  ros2 launch global_frame_bridge global_frame_bridge.launch.py
  ros2 launch global_frame_bridge global_frame_bridge.launch.py namespace:=a drone_id:=0
  ros2 launch global_frame_bridge global_frame_bridge.launch.py lock_transform:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # ==================== 启动参数配置 ====================
    # 无人机身份参数
    namespace = LaunchConfiguration("namespace", default="a")
    drone_id = LaunchConfiguration("drone_id", default="0")

    # 全局坐标系与转换策略参数
    world_frame = LaunchConfiguration("world_frame", default="world")
    lock_transform = LaunchConfiguration("lock_transform", default="true")
    use_static_transform = LaunchConfiguration("use_static_transform", default="false")

    # ==================== 参数声明 ====================
    # 无人机身份参数
    namespace_arg = DeclareLaunchArgument(
        "namespace",
        default_value=namespace,
        description="无人机命名空间"
    )
    drone_id_arg = DeclareLaunchArgument(
        "drone_id",
        default_value=drone_id,
        description="无人机编号"
    )

    # 全局坐标系与转换策略参数
    world_frame_arg = DeclareLaunchArgument(
        "world_frame",
        default_value=world_frame,
        description="全局坐标系 frame_id"
    )
    lock_transform_arg = DeclareLaunchArgument(
        "lock_transform",
        default_value=lock_transform,
        description="是否在获得有效重定位后锁定 camera_init 到 world 的转换"
    )
    use_static_transform_arg = DeclareLaunchArgument(
        "use_static_transform",
        default_value=use_static_transform,
        description="是否使用 launch 中配置的静态转换替代重定位转换"
    )

    # ==================== 节点启动 ====================
    # 全局坐标桥节点：负责局部坐标话题到 world 坐标话题的转换与发布
    global_frame_bridge_node = Node(
        package="global_frame_bridge",
        executable="global_frame_bridge_node",
        name=["drone_", drone_id, "_global_frame_bridge"],
        namespace=namespace,
        output="screen",
        # 输入输出话题统一挂在当前无人机 namespace 下：
        #   local_*       为 FAST-LIO / DCL-SLAM 局部坐标输入
        #   relocalized_* 为 DCL-SLAM 重定位输入
        #   *_world       为发布给规划器使用的全局坐标输出
        remappings=[
            ("local_odom", ["drone_", drone_id, "_Odometry"]),
            ("local_odom_high", ["drone_", drone_id, "_Odom_high_fre"]),
            ("local_cloud", ["drone_", drone_id, "_cloud_registered"]),
            ("local_path", "path"),
            ("relocalized_odom", "relocalization/odometry"),
            ("odom_world", ["drone_", drone_id, "_Odometry_world"]),
            ("odom_high_world", ["drone_", drone_id, "_Odom_high_fre_world"]),
            ("cloud_world", ["drone_", drone_id, "_cloud_registered_world"]),
            ("path_world", "path_world"),
        ],
        # 坐标系与转换控制参数；静态转换默认全零，仅在 use_static_transform 为 true 时生效
        parameters=[{
            "world_frame": world_frame,
            "camera_init_frame": [namespace, "/camera_init"],
            "body_frame": [namespace, "/body"],
            "lock_transform": lock_transform,
            "use_static_transform": use_static_transform,
            "publish_tf": True,
            "static_transform.x": 0.0,
            "static_transform.y": 0.0,
            "static_transform.z": 0.0,
            "static_transform.roll": 0.0,
            "static_transform.pitch": 0.0,
            "static_transform.yaw": 0.0,
        }],
    )

    # ==================== 返回 Launch 描述 ====================
    return LaunchDescription([
        # 无人机身份参数
        namespace_arg,
        drone_id_arg,

        # 全局坐标系与转换策略参数
        world_frame_arg,
        lock_transform_arg,
        use_static_transform_arg,

        # 节点启动
        global_frame_bridge_node,
    ])
