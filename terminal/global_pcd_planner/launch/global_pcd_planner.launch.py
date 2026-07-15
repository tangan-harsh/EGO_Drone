from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    namespace = LaunchConfiguration("namespace")
    drone_id = LaunchConfiguration("drone_id")
    pcd_path = LaunchConfiguration("pcd_path")
    resolution = LaunchConfiguration("resolution")
    inflation_radius = LaunchConfiguration("inflation_radius")
    planning_z = LaunchConfiguration("planning_z")
    enable_ray_clearing = LaunchConfiguration("enable_ray_clearing")
    clearing_ttl = LaunchConfiguration("clearing_ttl")
    ray_step = LaunchConfiguration("ray_step")
    hit_keep_radius = LaunchConfiguration("hit_keep_radius")
    effective_grid_publish_period = LaunchConfiguration("effective_grid_publish_period")
    enable_corrected_global_pcd = LaunchConfiguration("enable_corrected_global_pcd")
    voxel_resolution_z = LaunchConfiguration("voxel_resolution_z")
    corrected_map_publish_period = LaunchConfiguration("corrected_map_publish_period")
    goal_topic = LaunchConfiguration("goal_topic")

    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="a"),
        DeclareLaunchArgument("drone_id", default_value="0"),
        DeclareLaunchArgument("pcd_path", default_value="/home/isaac/ws_drone_total/maps/site_001/global_map_ds.pcd"),
        DeclareLaunchArgument("resolution", default_value="0.6"),
        DeclareLaunchArgument("inflation_radius", default_value="0.35"),
        DeclareLaunchArgument("planning_z", default_value="0.3"),
        DeclareLaunchArgument("enable_ray_clearing", default_value="true"),
        DeclareLaunchArgument("clearing_ttl", default_value="2.0"),
        DeclareLaunchArgument("ray_step", default_value="0.15"),
        DeclareLaunchArgument("hit_keep_radius", default_value="0.45"),
        DeclareLaunchArgument("effective_grid_publish_period", default_value="1.0"),
        DeclareLaunchArgument("enable_corrected_global_pcd", default_value="true"),
        DeclareLaunchArgument("voxel_resolution_z", default_value="0.6"),
        DeclareLaunchArgument("corrected_map_publish_period", default_value="1.0"),
        DeclareLaunchArgument("goal_topic", default_value="/goal_with_type"),
        Node(
            package="global_pcd_planner",
            executable="global_pcd_planner_node",
            name=["drone_", drone_id, "_global_pcd_planner"],
            namespace=namespace,
            output="screen",
            remappings=[
                ("odom", ["drone_", drone_id, "_Odometry_world"]),
                ("cloud", ["drone_", drone_id, "_cloud_registered_world"]),
                ("goal", "/move_base_simple/goal"),
                ("global_path", ["drone_", drone_id, "_planning/global_path"]),
                ("pcd_map", ["drone_", drone_id, "_global_pcd_map"]),
                ("effective_grid_cloud", ["drone_", drone_id, "_planning/effective_grid_cloud"]),
                ("corrected_global_pcd", ["drone_", drone_id, "_planning/corrected_global_pcd"]),
            ],
            parameters=[{
                "pcd_path": pcd_path,
                "world_frame": "world",
                "resolution": resolution,
                "inflation_radius": inflation_radius,
                "planning_z": planning_z,
                "obstacle_min_z": -1.0,
                "obstacle_max_z": 3.0,
                "map_margin": 2.0,
                "path_min_spacing": 0.5,
                "enable_ray_clearing": enable_ray_clearing,
                "clearing_ttl": clearing_ttl,
                "ray_step": ray_step,
                "hit_keep_radius": hit_keep_radius,
                "effective_grid_publish_period": effective_grid_publish_period,
                "enable_corrected_global_pcd": enable_corrected_global_pcd,
                "voxel_resolution_z": voxel_resolution_z,
                "corrected_map_publish_period": corrected_map_publish_period,
                "goal_topic": goal_topic,
            }],
        ),
    ])
