"""
无人机相机图传节点启动文件。

该文件启动 camera_streamer_node，用于从本机摄像头采集图像并发布压缩图传数据：

1. 打开指定 V4L2 摄像头设备
2. 按配置的分辨率和帧率采集图像
3. 使用 JPEG 质量参数控制压缩码率
4. 通过 namespace 区分不同无人机的相机节点和话题

常用命令：
  ros2 launch drone_camera camera_streamer.launch.py
  ros2 launch drone_camera camera_streamer.launch.py namespace:=a camera_device:=/dev/video0
  ros2 launch drone_camera camera_streamer.launch.py width:=640 height:=480 fps:=20.0 jpeg_quality:=60
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # ==================== 启动参数配置 ====================
    # 无人机身份参数
    namespace = LaunchConfiguration("namespace", default="a")

    # 相机设备参数
    camera_device = LaunchConfiguration("camera_device", default="/dev/video0")

    # 图像采集参数
    width = LaunchConfiguration("width", default="640")
    height = LaunchConfiguration("height", default="480")
    fps = LaunchConfiguration("fps", default="10.0")
    jpeg_quality = LaunchConfiguration("jpeg_quality", default="60")

    # ==================== 参数声明 ====================
    # 无人机身份参数
    namespace_arg = DeclareLaunchArgument(
        "namespace",
        default_value=namespace,
        description="无人机命名空间"
    )

    # 相机设备参数
    camera_device_arg = DeclareLaunchArgument(
        "camera_device",
        default_value=camera_device,
        description="摄像头设备路径，例如 /dev/video0"
    )

    # 图像采集参数
    width_arg = DeclareLaunchArgument(
        "width",
        default_value=width,
        description="采集图像宽度，单位像素"
    )
    height_arg = DeclareLaunchArgument(
        "height",
        default_value=height,
        description="采集图像高度，单位像素"
    )
    fps_arg = DeclareLaunchArgument(
        "fps",
        default_value=fps,
        description="采集帧率"
    )
    jpeg_quality_arg = DeclareLaunchArgument(
        "jpeg_quality",
        default_value=jpeg_quality,
        description="JPEG 压缩质量，范围 1-100"
    )

    # ==================== 节点启动 ====================
    # 相机图传节点：负责图像采集、JPEG 压缩和 ROS 2 图传发布
    camera_streamer_node = Node(
        package="drone_camera",
        executable="camera_streamer_node",
        name="camera_streamer",
        namespace=namespace,
        output="screen",
        parameters=[{
            "camera_device": camera_device,
            "width": width,
            "height": height,
            "fps": fps,
            "jpeg_quality": jpeg_quality,
        }],
    )

    # ==================== 返回 Launch 描述 ====================
    return LaunchDescription([
        # 无人机身份参数
        namespace_arg,

        # 相机设备参数
        camera_device_arg,

        # 图像采集参数
        width_arg,
        height_arg,
        fps_arg,
        jpeg_quality_arg,

        # 节点启动
        camera_streamer_node,
    ])
