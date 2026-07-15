import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition, UnlessCondition
from launch_ros.actions import Node

def generate_launch_description():
    # LaunchConfigurations (only params passed from parent launch)
    drone_id = LaunchConfiguration('drone_id', default=0)
    namespace = LaunchConfiguration('namespace', default='a')
    flight_type = LaunchConfiguration('flight_type', default=2)
    odom_high_topic = LaunchConfiguration('odometry_high_topic', default='Odom_high_fre')
    odometry_topic = LaunchConfiguration('odometry_topic', default='Odometry')
    cloud_topic = LaunchConfiguration('cloud_topic', default='cloud_registered')

    # DeclareLaunchArguments
    drone_id_arg = DeclareLaunchArgument('drone_id', default_value=drone_id, description='Drone ID')
    namespace_arg = DeclareLaunchArgument('namespace', default_value=namespace, description='ROS namespace')
    flight_type_arg = DeclareLaunchArgument('flight_type', default_value=flight_type, description='flight_type')
    odom_high_topic_arg = DeclareLaunchArgument('odometry_high_topic', default_value=odom_high_topic, description='High-frequency odometry topic')
    odometry_topic_arg = DeclareLaunchArgument('odometry_topic', default_value=odometry_topic, description='Odometry topic')
    cloud_topic_arg = DeclareLaunchArgument('cloud_topic', default_value=cloud_topic, description='Point cloud topic')

    common_parameters = [
            {'fsm/flight_type': flight_type},
            {'fsm/thresh_replan_time': 1.0},
            {'fsm/thresh_no_replan_meter': 0.3},
            {'fsm/planning_horizon': 5.0},
            {'fsm/planning_horizen_time': 3.0},
            {'fsm/emergency_time': 1.0},
            {'fsm/realworld_experiment': True},
            {'fsm/fail_safe': True},

            {'fsm/takeoff_hover_altitude': 0.3},

            {'fsm/landing_touchdown_height': 0.05},
            {'fsm/landing_stable_count': 1},
            {'fsm/landing_timeout': 30.0},
            {'fsm/landing_hover_duration': 3.0},
            {'fsm/landing_descent_speed': 0.3},
            {'fsm/landing_touchdown_vel_thresh': 0.20},
            {'fsm/landing_touchdown_acc_thresh': 3.0},

            {'fsm/fine_align_timeout': 100.0},
            {'fsm/fine_align_xy_thresh': 15.0},
            {'fsm/fine_align_reset_thresh': 20.0},
            {'fsm/fine_align_stable_count': 8},

            {'fsm/descend_z_thresh': 0.0},
            {'fsm/descend_speed': 0.3},
            {'fsm/descend_kp': 0.006},
            {'fsm/descend_kd': 0.0012},
            {'fsm/descend_xy_kp': 0.8}, #0.5
            {'fsm/descend_xy_kd': 0.2}, #0.024
            {'fsm/descend_xy_max_speed': 0.10}, #0.05
            {'fsm/descend_target_z_pickup': 0.33},
            {'fsm/descend_target_z_place': 0.35},
            
            {'fsm/rise_speed': 0.1},
            {'fsm/rise_target_height': 0.5},

            {'vision/kp_vision_xy': 0.020},
            {'vision/kd_vision_xy': 0.004},
            {'vision/max_vision_vel': 0.12},
            {'vision/min_vision_vel': 0.025},
            {'vision/vision_deadband_px': 6.0},
            {'vision/derivative_filter_alpha': 0.75},
            {'vision/image_cx': 260.0},
            {'vision/image_cy': 175.0},
            {'vision/pixel_to_meter_scale': 0.04},

            {'fsm/waypoint_num': 2},
            {'fsm/waypoint0_x': 0.5},
            {'fsm/waypoint0_y': 0.0},
            {'fsm/waypoint0_z': 0.3},
            {'fsm/waypoint0_type': 0},
            {'fsm/waypoint0_yaw': -1.0},
            {'fsm/waypoint0_dwell': 0.0},
            {'fsm/waypoint1_x': 1.3},
            {'fsm/waypoint1_y': 1.3},
            {'fsm/waypoint1_z': 0.3},
            {'fsm/waypoint1_type': 3},
            {'fsm/waypoint1_yaw': -1.0},
            {'fsm/waypoint1_dwell': 0.0},
            {'fsm/waypoint2_x': 0.0},
            {'fsm/waypoint2_y': 2.0},
            {'fsm/waypoint2_z': 0.4},
            {'fsm/waypoint2_type': 0},
            {'fsm/waypoint2_yaw': -1.0},
            {'fsm/waypoint2_dwell': 0.0},
            {'fsm/waypoint3_x': 2.0},
            {'fsm/waypoint3_y': 0.0},
            {'fsm/waypoint3_z': 0.4},
            {'fsm/waypoint3_type': 0},
            {'fsm/waypoint3_yaw': -1.0},
            {'fsm/waypoint3_dwell': 0.0},
            {'fsm/waypoint4_x': 4.5},
            {'fsm/waypoint4_y': 0.0},
            {'fsm/waypoint4_z': 0.4},
            {'fsm/waypoint4_type': 0},
            {'fsm/waypoint4_yaw': -1.0},
            {'fsm/waypoint4_dwell': 0.0},

            {'grid_map/resolution': 0.1},
            {'grid_map/map_size_x': 50.0},
            {'grid_map/map_size_y': 25.0},
            {'grid_map/map_size_z': 2.0},
            {'grid_map/local_update_range_x': 5.5},
            {'grid_map/local_update_range_y': 5.5},
            {'grid_map/local_update_range_z': 4.5},
            {'grid_map/obstacles_inflation': 0.05},
            {'grid_map/local_map_margin': 10},
            {'grid_map/ground_height': -0.38},
            {'grid_map/cx': 321.04638671875},
            {'grid_map/cy': 243.44969177246094},
            {'grid_map/fx': 387.229248046875},
            {'grid_map/fy': 387.229248046875},
            {'grid_map/use_depth_filter': True},
            {'grid_map/depth_filter_tolerance': 0.15},
            {'grid_map/depth_filter_maxdist': 5.0},
            {'grid_map/depth_filter_mindist': 0.2},
            {'grid_map/depth_filter_margin': 2},
            {'grid_map/k_depth_scaling_factor': 1000.0},
            {'grid_map/skip_pixel': 2},
            {'grid_map/p_hit': 0.65},
            {'grid_map/p_miss': 0.35},
            {'grid_map/p_min': 0.12},
            {'grid_map/p_max': 0.90},
            {'grid_map/p_occ': 0.80},
            {'grid_map/min_ray_length': 0.1},
            {'grid_map/max_ray_length': 4.5},

            {'grid_map/virtual_ceil_height': 2.9},
            {'grid_map/visualization_truncate_height': 1.8},
            {'grid_map/show_occ_time': False},
            {'grid_map/pose_type': 2},
            {'grid_map/frame_id': "world"},
            {'manager/max_vel': 0.4},
            {'manager/max_acc': 0.8},
            {'manager/max_jerk': 4.0},
            {'manager/control_points_distance': 0.04},
            {'manager/feasibility_tolerance': 0.05},
            {'manager/planning_horizon': 5.0},
            {'manager/use_distinctive_trajs': True},
            {'manager/drone_id': drone_id},
            {'optimization/lambda_smooth': 1.0},
            {'optimization/lambda_collision': 0.5},
            {'optimization/lambda_feasibility': 0.1},
            {'optimization/lambda_fitness': 1.0},
            {'optimization/dist0': 0.3},
            {'optimization/swarm_clearance': 0.8},
            {'optimization/max_vel': 0.4},
            {'optimization/max_acc': 0.8},
            {'bspline/limit_vel': 0.4},
            {'bspline/limit_acc': 0.8},
            {'bspline/limit_ratio': 1.1},
            {'prediction/obj_num': 10},
            {'prediction/lambda': 1.0},
            {'prediction/predict_rate': 1.0}
        ]

    # Ego Planner Node (prefixed sensor topics, simulation style)
    ego_planner_node_prefixed = Node(
        package='ego_planner',
        executable='ego_planner_node',
        name=['drone_', drone_id, '_ego_planner_node'],
        namespace=namespace,
        output='screen',
        remappings=[
            ('odom_world', ['drone_', drone_id, '_', odometry_topic]),
            ('planning/bspline', ['drone_', drone_id, '_planning/bspline']),
            ('planning/data_display', ['drone_', drone_id, '_planning/data_display']),
            ('control_mode', ['drone_', drone_id, '_planning/control_mode']),
            ('vision_pos_cmd', ['drone_', drone_id, '_planning/vision_pos_cmd']),
            ('target_position', ['drone_', drone_id, '_planning/target_position']),
            ('global_path', ['drone_', drone_id, '_planning/global_path']),
            ('planning/broadcast_bspline_from_planner', '/broadcast_bspline'),
            ('planning/broadcast_bspline_to_planner', '/broadcast_bspline'),

            ('goal_point', ['drone_', drone_id, '_plan_vis/goal_point']),
            ('global_list', ['drone_', drone_id, '_plan_vis/global_list']),
            ('init_list', ['drone_', drone_id, '_plan_vis/init_list']),
            ('optimal_list', ['drone_', drone_id, '_plan_vis/optimal_list']),
            ('a_star_list', ['drone_', drone_id, '_plan_vis/a_star_list']),

            ('grid_map/odom', ['drone_', drone_id, '_', odom_high_topic]),
            ('grid_map/cloud', ['drone_', drone_id, '_', cloud_topic]),
            ('grid_map/pose', ['drone_', drone_id, '_pcl_render_node/camera_pose']),
            ('grid_map/depth', ['drone_', drone_id, '_pcl_render_node/depth']),
            ('grid_map/occupancy_inflate', ['drone_', drone_id, '_grid/grid_map/occupancy_inflate'])
        ],
        parameters=common_parameters
    )



    # Create LaunchDescription
    ld = LaunchDescription()

    # Add LaunchArguments
    ld.add_action(drone_id_arg)
    ld.add_action(namespace_arg)
    ld.add_action(flight_type_arg)
    ld.add_action(odom_high_topic_arg)
    ld.add_action(odometry_topic_arg)
    ld.add_action(cloud_topic_arg)

    # Add Node
    ld.add_action(ego_planner_node_prefixed)

    return ld
