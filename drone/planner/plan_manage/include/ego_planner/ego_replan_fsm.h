#ifndef _REBO_REPLAN_FSM_H_
#define _REBO_REPLAN_FSM_H_

#include <Eigen/Eigen>
#include <algorithm>
#include <iostream>
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "std_msgs/msg/int8.hpp"
#include "std_msgs/msg/int16.hpp"
#include <vector>
#include "visualization_msgs/msg/marker.hpp"

#include "bspline_opt/bspline_optimizer.h"
#include "plan_env/grid_map.h"
#include "traj_utils/msg/bspline.hpp"
#include "traj_utils/msg/multi_bsplines.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "traj_utils/msg/data_disp.hpp"
#include "traj_utils/msg/electromagnet_cmd.hpp"
#include "drone_task_interfaces/msg/global_path_with_goal.hpp"
#include "ego_planner/planner_manager.h"
#include "traj_utils/planning_visualization.h"
#include "pid_control_ego_pkg/vision_pid_controller.hpp"
#include "traj_utils/msg/vision_detect_result.hpp"
#include "std_srvs/srv/set_bool.hpp"

using std::vector;

enum WAYPOINT_TYPE
{
  WP_NORMAL = 0, // Reach point, continue to next waypoint
  WP_PICKUP = 1, // Reach point, activate electromagnet, dwell
  WP_PLACE = 2,  // Reach point, deactivate electromagnet, dwell
  WP_LAND = 3    // Reach point, initiate landing sequence
};

enum WP_ACTION_PHASE
{
  PHASE_HOVER_DETECT = 0,  // Hover, wait for vision detection
  PHASE_FINE_ALIGN,        // XY pixel error fine alignment
  PHASE_DESCEND,           // Laser altimeter descent
  PHASE_ACTUATE,           // Electromagnet action
  PHASE_RISE,              // Rise back up after pickup/place
  PHASE_CONFIRM,           // Close camera, switch back to TRACK_TRAJ, advance waypoint
};

struct Waypoint
{
  Eigen::Vector3d position;
  WAYPOINT_TYPE type;
  double yaw_deg;    // -1 means maintain current heading
  double dwell_time; // seconds, for PICKUP/PLACE only
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

namespace ego_planner
{

  class EGOReplanFSM
  {

  private:
    /* ---------- flag ---------- */
    enum FSM_EXEC_STATE
    {
      INIT,
      WAIT_TARGET,
      TAKEOFF_HOVER,
      GEN_NEW_TRAJ,
      REPLAN_TRAJ,
      EXEC_TRAJ,
      EXEC_WAYPOINT_ACTION,
      LANDING,
      EMERGENCY_STOP,
      SEQUENTIAL_START
    };
    enum TARGET_TYPE
    {
      MANUAL_TARGET = 1,
      PRESET_TARGET = 2,
      REFENCE_PATH = 3
    };

    /* planning utils */
    EGOPlannerManager::Ptr planner_manager_;
    PlanningVisualization::Ptr visualization_;
    traj_utils::msg::DataDisp data_disp_;
    traj_utils::msg::MultiBsplines multi_bspline_msgs_buf_;

    /* parameters */
    int target_type_; // 1 mannual select, 2 hard code
    double no_replan_thresh_, replan_thresh_;
    double waypoints_[50][3];
    int waypoint_num_, wp_id_;
    double planning_horizen_, planning_horizen_time_;
    double emergency_time_;
    bool flag_realworld_experiment_;
    bool enable_fail_safe_;

    /* planning data */
    bool have_trigger_, have_target_, have_odom_, have_new_target_, have_recv_pre_agent_;
    bool have_hover_target_;
    FSM_EXEC_STATE exec_state_;
    int continously_called_times_{0};

    Eigen::Vector3d odom_pos_, odom_vel_, odom_acc_; // odometry state
    Eigen::Quaterniond odom_orient_;

    Eigen::Vector3d init_pt_, start_pt_, start_vel_, start_acc_, start_yaw_; // start state
    Eigen::Vector3d end_pt_, end_vel_;                                       // goal state
    Eigen::Vector3d local_target_pt_, local_target_vel_;                     // local target state
    double current_yaw_deg_;
    double planned_target_yaw_deg_;
    std::vector<Waypoint> wps_;
    int current_wp_;
    int final_goal_{0};

    // Takeoff hover
    double takeoff_hover_altitude_;
    double takeoff_hover_start_x_, takeoff_hover_start_y_;  // fixed XY for hover
    int takeoff_hover_stable_count_;
    int takeoff_hover_stable_thresh_;
    bool takeoff_hover_reached_;
    bool need_takeoff_hover_;           // true when launching from ground
    bool takeoff_request_sent_;
    Eigen::Vector3d pending_goal_pt_;   // goal stored during takeoff hover
    bool has_pending_global_path_;
    std::vector<Eigen::Vector3d> pending_global_waypoints_;

    // Waypoint action
    rclcpp::Publisher<traj_utils::msg::ElectromagnetCmd>::SharedPtr electromagnet_pub_;
    rclcpp::Time wp_action_start_time_;

    // Vision-guided pickup/place (EXEC_WAYPOINT_ACTION sub-phases)
    WP_ACTION_PHASE wp_action_phase_;

    double fine_align_timeout_;
    double fine_align_xy_thresh_;
    double fine_align_reset_thresh_;
    int fine_align_stable_count_;
    int fine_align_stable_thresh_;
    double descend_z_thresh_;
    double target_z;
    double descend_speed_;
    double descend_kp_;
    double descend_kd_;
    double descend_xy_kp_;
    double descend_xy_kd_;
    double descend_xy_max_speed_;
    Eigen::Vector2d descend_hold_xy_;
    bool descend_hold_xy_initialized_;
    double last_descend_height_error_cm_;
    bool descend_derivative_initialized_;
    Eigen::Vector2d actuate_hold_xy_;
    double actuate_hold_height_cm_;
    bool actuate_hold_initialized_;
    rclcpp::Time phase_start_time_;

    // Vision subscriptions
    rclcpp::Subscription<drone_task_interfaces::msg::VisionDetectResult>::SharedPtr vision_result_sub_;
    rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr dual_verified_sub_;
    rclcpp::Subscription<std_msgs::msg::Int16>::SharedPtr height_sub_;

    // Vision state
    drone_task_interfaces::msg::VisionDetectResult latest_vision_result_;
    bool vision_detected_;
    int8_t dual_verified_;
    int16_t current_height_cm_;

    // Descent target Z for pickup/place
    double descend_target_z_pickup_;
    double descend_target_z_place_;

    // Rise after pickup/place
    double rise_speed_;
    double rise_target_height_;

    // One-shot guard for electromagnet command in PHASE_ACTUATE
    bool em_cmd_sent_;

    // VisionPIDController (reuses existing class)
    std::shared_ptr<pid_control_pkg::VisionPIDController> vision_pid_;

    // Camera service client
    rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr camera_enable_client_;

    // Vision-guided PositionCommand publisher (fine align & descend phases)
    rclcpp::Publisher<quadrotor_msgs::msg::PositionCommand>::SharedPtr vision_pos_cmd_pub_;

    // Landing
    double landing_touchdown_height_;
    double landing_target_z_;            // ramped descent target Z
    double landing_start_x_, landing_start_y_;  // fixed XY during descent
    int landing_stable_count_;
    int landing_stable_thresh_;
    bool landing_lock_sent_;
    rclcpp::Time landing_start_time_;
    double landing_timeout_;
    double landing_descent_speed_;       // constant descent speed (m/s)
    double landing_start_z_;            // Z at descent phase start
    double landing_prev_vel_z_;         // previous frame Z velocity for accel estimation
    double landing_touchdown_vel_thresh_; // velocity decrease threshold (m/s)
    double landing_touchdown_acc_thresh_; // acceleration spike threshold (m/s²)

    // One-time init flags (replace broken continously_called_times_ == 1 pattern)
    bool takeoff_hover_initialized_{false};
    bool wp_action_initialized_{false};
    bool landing_initialized_{false};

    // Landing hover-before-descent
    bool landing_hover_done_{false};
    double landing_hover_duration_{5.0};
    double landing_hover_target_z_;

    // Lock command
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr drone_lock_pub_;
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr drone_takeoff_pub_;

    bool flag_escape_emergency_;

    /* ROS utils */
    rclcpp::Node::SharedPtr node_;
    rclcpp::TimerBase::SharedPtr exec_timer_, safety_timer_;

    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr waypoint_sub_;
    rclcpp::Subscription<drone_task_interfaces::msg::GlobalPathWithGoal>::SharedPtr global_path_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<traj_utils::msg::MultiBsplines>::SharedPtr swarm_trajs_sub_;
    rclcpp::Subscription<traj_utils::msg::Bspline>::SharedPtr broadcast_bspline_sub_;
    rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr trigger_sub_;

    // rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr replan_pub_;
    // rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr new_pub_;
    rclcpp::Publisher<traj_utils::msg::Bspline>::SharedPtr bspline_pub_;
    rclcpp::Publisher<traj_utils::msg::DataDisp>::SharedPtr data_disp_pub_;
    rclcpp::Publisher<traj_utils::msg::MultiBsplines>::SharedPtr swarm_trajs_pub_;
    rclcpp::Publisher<traj_utils::msg::Bspline>::SharedPtr broadcast_bspline_pub_;
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr control_mode_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr target_position_pub_;

    /* helper functions */
    bool callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj); // front-end and back-end method
    bool callEmergencyStop(Eigen::Vector3d stop_pos);                          // front-end and back-end method
    bool planFromGlobalTraj(const int trial_times = 1);
    bool planFromCurrentTraj(const int trial_times = 1);
    bool handleCloseToGoalPlanningFailure();

    /* return value: std::pair< Times of the same state be continuously called, current continuously called state > */
    void changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call);
    std::pair<int, EGOReplanFSM::FSM_EXEC_STATE> timesOfConsecutiveStateCalls();
    void printFSMExecState();

    void readGivenWps();
    void planNextWaypoint(const Eigen::Vector3d next_wp);

    void publishPIDTarget(double x, double y, double z, double yaw);
    void getLocalTarget();

    /* ROS functions */
    void execFSMCallback();
    void checkCollisionCallback();
    void waypointCallback(const std::shared_ptr<const geometry_msgs::msg::PoseStamped> &msg);
    void globalPathCallback(const std::shared_ptr<const drone_task_interfaces::msg::GlobalPathWithGoal> &msg);
    void triggerCallback(const std::shared_ptr<const std_msgs::msg::UInt8> &msg);
    void odometryCallback(const std::shared_ptr<const nav_msgs::msg::Odometry> &msg);
    void swarmTrajsCallback(const std::shared_ptr<const traj_utils::msg::MultiBsplines> &msg);
    void BroadcastBsplineCallback(const std::shared_ptr<const traj_utils::msg::Bspline> &msg);

    bool checkCollision();
    void publishSwarmTrajs(bool startup_pub);
    void publishControlMode(uint8_t mode);
    void publishHoverTargetFromLastWaypoint();
    void visionResultCallback(const std::shared_ptr<const drone_task_interfaces::msg::VisionDetectResult> &msg);
    void dualVerifiedCallback(const std::shared_ptr<const std_msgs::msg::Int8> &msg);
    void heightCallback(const std::shared_ptr<const std_msgs::msg::Int16> &msg);
    Eigen::Vector3d calculateXyHoldVelocityBody(const Eigen::Vector2d &hold_xy) const;
    void publishVisionPositionCmd(const Eigen::Vector3d &vel_body, double vel_z_world);

  public:
    EGOReplanFSM(/* args */)
    {
    }
    ~EGOReplanFSM()
    {
    }

    void init(rclcpp::Node::SharedPtr &node);

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };

} // namespace ego_planner

#endif
