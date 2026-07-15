
#include <ego_planner/ego_replan_fsm.h>

#include <algorithm>
#include <cmath>
#include <limits>

#include <quadrotor_msgs/msg/position_command.hpp>

namespace ego_planner
{



  void EGOReplanFSM::init(rclcpp::Node::SharedPtr &node)
  {
    // 保存节点句柄，后续参数读取与通信接口创建都依赖该节点。
    node_ = node;
    
    // 初始化 FSM 与关键运行标志，确保系统从已知状态启动。
    current_wp_ = 0;
    exec_state_ = FSM_EXEC_STATE::INIT;
    have_target_ = false;
    have_odom_ = false;
    have_recv_pre_agent_ = false;
    have_hover_target_ = false;
    current_yaw_deg_ = 0.0;
    planned_target_yaw_deg_ = std::numeric_limits<double>::quiet_NaN();

    // 声明 FSM 参数（若外部未配置则使用默认值）。
    node_->declare_parameter("fsm/flight_type", -1);
    node_->declare_parameter("fsm/thresh_replan_time", -1.0);
    node_->declare_parameter("fsm/thresh_no_replan_meter", -1.0);
    node_->declare_parameter("fsm/planning_horizon", -1.0);
    node_->declare_parameter("fsm/planning_horizen_time", -1.0);
    node_->declare_parameter("fsm/emergency_time", 1.0);
    node_->declare_parameter("fsm/realworld_experiment", false);
    node_->declare_parameter("fsm/fail_safe", true);

    // 读取参数到成员变量，用于后续状态机与规划逻辑。
    node_->get_parameter("fsm/flight_type", target_type_);
    node_->get_parameter("fsm/thresh_replan_time", replan_thresh_);
    node_->get_parameter("fsm/thresh_no_replan_meter", no_replan_thresh_);
    node_->get_parameter("fsm/planning_horizon", planning_horizen_);
    node_->get_parameter("fsm/planning_horizen_time", planning_horizen_time_);
    node_->get_parameter("fsm/emergency_time", emergency_time_);
    node_->get_parameter("fsm/realworld_experiment", flag_realworld_experiment_);
    node_->get_parameter("fsm/fail_safe", enable_fail_safe_);

    // 起飞悬停参数
    node_->declare_parameter("fsm/takeoff_hover_altitude", 0.3);
    node_->get_parameter("fsm/takeoff_hover_altitude", takeoff_hover_altitude_);
    takeoff_hover_stable_thresh_ = 15;
    takeoff_hover_reached_ = false;
    takeoff_hover_stable_count_ = 0;
    need_takeoff_hover_ = false;
    takeoff_request_sent_ = false;
    pending_goal_pt_.setZero();
    has_pending_global_path_ = false;
    pending_global_waypoints_.clear();

    // 降落参数
    node_->declare_parameter("fsm/landing_touchdown_height", 0.08);
    node_->declare_parameter("fsm/landing_stable_count", 50);
    node_->declare_parameter("fsm/landing_timeout", 30.0);
    node_->get_parameter("fsm/landing_touchdown_height", landing_touchdown_height_);
    node_->get_parameter("fsm/landing_stable_count", landing_stable_thresh_);
    node_->get_parameter("fsm/landing_timeout", landing_timeout_);
    node_->declare_parameter("fsm/landing_hover_duration", 5.0);
    node_->get_parameter("fsm/landing_hover_duration", landing_hover_duration_);
    node_->declare_parameter("fsm/landing_descent_speed", 0.3);
    node_->get_parameter("fsm/landing_descent_speed", landing_descent_speed_);
    node_->declare_parameter("fsm/landing_touchdown_vel_thresh", 0.15);
    node_->get_parameter("fsm/landing_touchdown_vel_thresh", landing_touchdown_vel_thresh_);
    node_->declare_parameter("fsm/landing_touchdown_acc_thresh", 5.0);
    node_->get_parameter("fsm/landing_touchdown_acc_thresh", landing_touchdown_acc_thresh_);
    landing_stable_count_ = 0;
    landing_lock_sent_ = false;
    landing_prev_vel_z_ = 0.0;

    // 视觉引导取放参数

    node_->declare_parameter("fsm/fine_align_timeout", 10.0);
    node_->declare_parameter("fsm/fine_align_xy_thresh", 50.0);
    node_->declare_parameter("fsm/fine_align_reset_thresh", 60.0);
    node_->declare_parameter("fsm/fine_align_stable_count", 5);
    node_->declare_parameter("fsm/descend_z_thresh", 1.0);
    node_->declare_parameter("fsm/descend_speed", 0.2);
    node_->declare_parameter("fsm/descend_kp", 0.01);
    node_->declare_parameter("fsm/descend_kd", 0.01);
    node_->declare_parameter("fsm/descend_xy_kp", 0.8);
    node_->declare_parameter("fsm/descend_xy_kd", 0.0);
    node_->declare_parameter("fsm/descend_xy_max_speed", 0.10);
    node_->declare_parameter("fsm/descend_target_z_pickup", 0.23);
    node_->declare_parameter("fsm/descend_target_z_place", 0.35);
    node_->declare_parameter("fsm/rise_speed", 0.2);
    node_->declare_parameter("fsm/rise_target_height", 1.0);

    node_->get_parameter("fsm/fine_align_timeout", fine_align_timeout_);
    node_->get_parameter("fsm/fine_align_xy_thresh", fine_align_xy_thresh_);
    node_->get_parameter("fsm/fine_align_reset_thresh", fine_align_reset_thresh_);
    fine_align_reset_thresh_ = std::max(fine_align_reset_thresh_, fine_align_xy_thresh_);
    node_->get_parameter("fsm/fine_align_stable_count", fine_align_stable_thresh_);
    fine_align_stable_thresh_ = std::max(1, fine_align_stable_thresh_);
    node_->get_parameter("fsm/descend_z_thresh", descend_z_thresh_);
    node_->get_parameter("fsm/descend_speed", descend_speed_);
    node_->get_parameter("fsm/descend_kp", descend_kp_);
    node_->get_parameter("fsm/descend_kd", descend_kd_);
    node_->get_parameter("fsm/descend_xy_kp", descend_xy_kp_);
    node_->get_parameter("fsm/descend_xy_kd", descend_xy_kd_);
    node_->get_parameter("fsm/descend_xy_max_speed", descend_xy_max_speed_);
    node_->get_parameter("fsm/descend_target_z_pickup", descend_target_z_pickup_);
    node_->get_parameter("fsm/descend_target_z_place", descend_target_z_place_);
    node_->get_parameter("fsm/rise_speed", rise_speed_);
    node_->get_parameter("fsm/rise_target_height", rise_target_height_);

    wp_action_phase_ = PHASE_HOVER_DETECT;
    fine_align_stable_count_ = 0;
    descend_hold_xy_initialized_ = false;
    descend_derivative_initialized_ = false;
    last_descend_height_error_cm_ = 0.0;
    actuate_hold_initialized_ = false;
    dual_verified_ = 0;
    current_height_cm_ = 0;

    // 实例化 VisionPIDController
    vision_pid_ = std::make_shared<pid_control_pkg::VisionPIDController>(node_);

    // 仿真中默认触发有效；实机模式通常等待外部触发信号。
    have_trigger_ = !flag_realworld_experiment_;

    // 读取预设航点参数（仅在 PRESET_TARGET 模式下会被使用）。
    node_->declare_parameter("fsm/waypoint_num", -1);
    node_->get_parameter("fsm/waypoint_num", waypoint_num_);

    for (int i = 0; i < waypoint_num_; i++)
    {
      node_->declare_parameter("fsm/waypoint" + to_string(i) + "_x", -1.0);
      node_->declare_parameter("fsm/waypoint" + to_string(i) + "_y", -1.0);
      node_->declare_parameter("fsm/waypoint" + to_string(i) + "_z", -1.0);
      node_->declare_parameter("fsm/waypoint" + to_string(i) + "_type", 0);
      node_->declare_parameter("fsm/waypoint" + to_string(i) + "_yaw", -1.0);
      node_->declare_parameter("fsm/waypoint" + to_string(i) + "_dwell", 0.0);

      node_->get_parameter("fsm/waypoint" + to_string(i) + "_x", waypoints_[i][0]);
      node_->get_parameter("fsm/waypoint" + to_string(i) + "_y", waypoints_[i][1]);
      node_->get_parameter("fsm/waypoint" + to_string(i) + "_z", waypoints_[i][2]);
    }

    // 初始化可视化与规划管理模块。
    visualization_.reset(new PlanningVisualization(node_));

    planner_manager_.reset(new EGOPlannerManager);

    planner_manager_->initPlanModules(node_, visualization_);

    planner_manager_->deliverTrajToOptimizer(); // store trajectories
    planner_manager_->setDroneIdtoOpt();

    // 创建主状态机与安全检查定时器。
    exec_timer_ = node_->create_wall_timer(std::chrono::milliseconds(10),
                                           std::bind(&EGOReplanFSM::execFSMCallback, this));

    safety_timer_ = node_->create_wall_timer(std::chrono::milliseconds(50),
                                             std::bind(&EGOReplanFSM::checkCollisionCallback, this));

    // 订阅里程计，作为状态估计输入。
    odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        "odom_world",
        rclcpp::QoS(1).best_effort(),
        [this](const std::shared_ptr<const nav_msgs::msg::Odometry> &msg)
        {
          this->odometryCallback(msg);
        });
    // std::bind(&EGOReplanFSM::odometryCallback, this, std::placeholders::_1));

    // 对于编队中的非首机（id>=1），订阅前序无人机的串行轨迹消息。
    if (planner_manager_->pp_.drone_id >= 1)
    {
      string sub_topic_name = string("/drone_") + std::to_string(planner_manager_->pp_.drone_id - 1) + string("_planning/swarm_trajs");
      swarm_trajs_sub_ = node_->create_subscription<traj_utils::msg::MultiBsplines>(
          sub_topic_name,
          rclcpp::QoS(10).best_effort(),
          [this](const std::shared_ptr<const traj_utils::msg::MultiBsplines> &msg)
          {
            this->swarmTrajsCallback(msg);
          });
    }

    // ros2 中topic名字中不能出现负号，单机id是-1需要处理
    // string pub_topic_name = string("/drone_") + std::to_string(planner_manager_->pp_.drone_id) + string("_planning/swarm_trajs");
    string pub_topic_name;
    if (planner_manager_->pp_.drone_id <= -1)
    {
      RCLCPP_INFO(node_->get_logger(), "single drone:%d", planner_manager_->pp_.drone_id);
      pub_topic_name = string("/drone_") + "single" + string("_planning/swarm_trajs");
    }else
    {
      pub_topic_name = string("/drone_") + std::to_string(planner_manager_->pp_.drone_id) + string("_planning/swarm_trajs");
    }
    
    // 发布串行启动用的多机轨迹消息。
    swarm_trajs_pub_ = node_->create_publisher<traj_utils::msg::MultiBsplines>(pub_topic_name, 10);

    // 广播单机 B-spline 轨迹（用于编队避碰）；同时订阅其他无人机广播。
    broadcast_bspline_pub_ = node_->create_publisher<traj_utils::msg::Bspline>("planning/broadcast_bspline_from_planner", 10);
    broadcast_bspline_sub_ = node_->create_subscription<traj_utils::msg::Bspline>(
        "planning/broadcast_bspline_to_planner",
        rclcpp::QoS(100).best_effort(),
        [this](const std::shared_ptr<const traj_utils::msg::Bspline> &msg)
        {
          this->BroadcastBsplineCallback(msg);
        });

    // 发布给轨迹服务器和调试可视化的数据通道。
    bspline_pub_ = node_->create_publisher<traj_utils::msg::Bspline>("planning/bspline", 10);
    data_disp_pub_ = node_->create_publisher<traj_utils::msg::DataDisp>("planning/data_display", 100);

    // 发布控制模式给仲裁器
    control_mode_pub_ = node_->create_publisher<std_msgs::msg::UInt8>("control_mode", 10);
    target_position_pub_ = node_->create_publisher<std_msgs::msg::Float32MultiArray>("target_position", 10);

    // 电磁铁控制与锁定指令发布
    electromagnet_pub_ = node_->create_publisher<traj_utils::msg::ElectromagnetCmd>("electromagnet/cmd", 10);
    drone_lock_pub_ = node_->create_publisher<std_msgs::msg::UInt8>("drone_lock", 10);
    drone_takeoff_pub_ = node_->create_publisher<std_msgs::msg::UInt8>("drone_takeoff", 10);

    dual_verified_sub_ = node_->create_subscription<std_msgs::msg::Int8>(
        "dual_validator/verified", rclcpp::QoS(10).best_effort(),
        std::bind(&EGOReplanFSM::dualVerifiedCallback, this, std::placeholders::_1));

    height_sub_ = node_->create_subscription<std_msgs::msg::Int16>(
        "height", rclcpp::QoS(10).best_effort(),
        std::bind(&EGOReplanFSM::heightCallback, this, std::placeholders::_1));

    // 视觉引导 PositionCommand 发布（精调 & 下降阶段）
    vision_pos_cmd_pub_ = node_->create_publisher<quadrotor_msgs::msg::PositionCommand>(
        "vision_pos_cmd", rclcpp::QoS(10).best_effort());

    // 摄像头 service 客户端
    camera_enable_client_ = node_->create_client<std_srvs::srv::SetBool>("camera/enable");

    // 手动目标模式：订阅 RViz 2D Goal 作为目标点输入。
    if (target_type_ == TARGET_TYPE::MANUAL_TARGET)
    {
      waypoint_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
          "/move_base_simple/goal",
          1,
          [this](const std::shared_ptr<const geometry_msgs::msg::PoseStamped> &msg)
          {
            this->waypointCallback(msg);
          });
    }
    // 预设航点模式：等待触发与 odom 就绪后，读取并规划首个航点。
    else if (target_type_ == TARGET_TYPE::PRESET_TARGET)
    {
      trigger_sub_ = node_->create_subscription<std_msgs::msg::UInt8>(
          "is_st_ready",
          1,
          [this](const std::shared_ptr<const std_msgs::msg::UInt8> &msg)
          {
            this->triggerCallback(msg);
          });

      RCLCPP_INFO(node_->get_logger(), "Wait for 1 second.");
      int count = 0;
      while (rclcpp::ok() && count++ < 1000)
      {
        rclcpp::spin_some(node_);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }

      RCLCPP_WARN(node_->get_logger(), "Waiting for trigger from [n3ctrl] from RC");

      while (rclcpp::ok() && (!have_odom_ || !have_trigger_))
      {
        rclcpp::spin_some(node_);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }

      // 进入任务前加载预设航点并进入起飞悬停。
      readGivenWps();
      changeFSMExecState(TAKEOFF_HOVER, "INIT");
    }
    // 全局参考路径模式：接收外部全局路径与目标信息（合并话题），不直接响应 RViz goal。
    else if (target_type_ == TARGET_TYPE::REFENCE_PATH)
    {
      global_path_sub_ = node_->create_subscription<drone_task_interfaces::msg::GlobalPathWithGoal>(
          "global_path",
          rclcpp::QoS(1).reliable(),
          [this](const std::shared_ptr<const drone_task_interfaces::msg::GlobalPathWithGoal> &msg)
          {
            this->globalPathCallback(msg);
          });

      RCLCPP_INFO(node_->get_logger(), "Waiting for global_path in REFENCE_PATH mode.");
    }
    else
      // 参数非法时仅报错，便于用户快速定位配置问题。
      cout << "Wrong target_type_ value! target_type_=" << target_type_ << endl;
  }

  void EGOReplanFSM::readGivenWps()

  {
    if (waypoint_num_ <= 0)
    {
      RCLCPP_ERROR(node_->get_logger(), "Wrong waypoint_num_ = %d", waypoint_num_);
      return;
    }

    wps_.resize(waypoint_num_);
    for (int i = 0; i < waypoint_num_; i++)
    {
      int wp_type;
      double wp_yaw, wp_dwell;
      node_->get_parameter("fsm/waypoint" + to_string(i) + "_type", wp_type);
      node_->get_parameter("fsm/waypoint" + to_string(i) + "_yaw", wp_yaw);
      node_->get_parameter("fsm/waypoint" + to_string(i) + "_dwell", wp_dwell);

      wps_[i].position = Eigen::Vector3d(waypoints_[i][0], waypoints_[i][1], waypoints_[i][2]);
      wps_[i].type = static_cast<WAYPOINT_TYPE>(wp_type);
      wps_[i].yaw_deg = wp_yaw;
      wps_[i].dwell_time = wp_dwell;
    }

    for (size_t i = 0; i < (size_t)waypoint_num_; i++)
    {
      Eigen::Vector4d color;
      switch (wps_[i].type)
      {
        case WP_NORMAL: color = Eigen::Vector4d(0, 0.5, 0.5, 1); break;
        case WP_PICKUP: color = Eigen::Vector4d(1, 0.5, 0, 1); break;
        case WP_PLACE:  color = Eigen::Vector4d(0, 1, 0, 1);   break;
        case WP_LAND:   color = Eigen::Vector4d(1, 0, 0, 1);   break;
      }
      visualization_->displayGoalPoint(wps_[i].position, color, 0.3, i);
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    wp_id_ = 0;
    current_wp_ = 0;
    final_goal_ = waypoint_num_ - 1;
  }

  void EGOReplanFSM::planNextWaypoint(const Eigen::Vector3d next_wp)
  {
    // 以当前里程计状态为起点，尝试生成到 next_wp 的全局参考轨迹。
    bool success = false;
    success = planner_manager_->planGlobalTraj(odom_pos_, odom_vel_, Eigen::Vector3d::Zero(), next_wp, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

    if (success)
    {
      // 记录当前全局目标终点，供后续局部目标截取与到达判定使用。
      end_pt_ = next_wp;

      // 将全局轨迹按固定时间步长离散采样，仅用于可视化显示。
      constexpr double step_size_t = 0.1;
      int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
      vector<Eigen::Vector3d> gloabl_traj(i_end);
      for (int i = 0; i < i_end; i++)
      {
        gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
      }

      // 新目标生效：速度终点清零，并置位“已有目标/新目标”标志。
      end_vel_.setZero();
      have_target_ = true;
      have_new_target_ = true;
      have_hover_target_ = true;

      // FSM 状态切换策略：
      // 1) 若当前在 WAIT_TARGET/TAKEOFF_HOVER，直接进入 GEN_NEW_TRAJ；
      // 2) 若正在执行轨迹，切到 REPLAN_TRAJ；
      // 3) 若已在生成/重规划回调中，保持异步状态推进，避免嵌套 spin 当前节点。
      if (exec_state_ == WAIT_TARGET || exec_state_ == TAKEOFF_HOVER || exec_state_ == EXEC_WAYPOINT_ACTION)
        changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
      else if (exec_state_ == EXEC_TRAJ)
        changeFSMExecState(REPLAN_TRAJ, "TRIG");
      else if (exec_state_ == GEN_NEW_TRAJ || exec_state_ == REPLAN_TRAJ || exec_state_ == SEQUENTIAL_START)
        changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
      else
      {
        changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
      }

      // 发布全局参考路径可视化。
      visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    }
    else
    {
      // 全局规划失败时仅报错，不修改现有执行轨迹与状态。
      RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory!");
    }
  }

  void EGOReplanFSM::triggerCallback(const std::shared_ptr<const std_msgs::msg::UInt8> &msg)
  {
    // 已经触发过一次后，后续消息直接忽略，避免重复进入启动流程。
    if (have_trigger_)
      return;

    have_trigger_ = true;
    cout << "Triggered!" << endl;
    init_pt_ = odom_pos_;

    // 取消订阅，使该回调真正只生效一次。
    trigger_sub_.reset();
  }

  void EGOReplanFSM::waypointCallback(const std::shared_ptr<const geometry_msgs::msg::PoseStamped> &msg)
  {
    if (msg->pose.position.z < -0.1)
      return;

    cout << "Triggered!" << endl;

    init_pt_ = odom_pos_;

    const auto &q = msg->pose.orientation;
    const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    planned_target_yaw_deg_ = std::atan2(siny_cosp, cosy_cosp) * 180.0 / M_PI;

    Eigen::Vector3d end_wp(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);

    // From ground: hover first before planning flight
    if (odom_pos_(2) < 0.3 && !takeoff_hover_reached_)
    {
      pending_goal_pt_ = end_wp;
      have_target_ = true;
      need_takeoff_hover_ = true;
      changeFSMExecState(TAKEOFF_HOVER, "TRIG");
      return;
    }

    planNextWaypoint(end_wp);
  }

  void EGOReplanFSM::globalPathCallback(const std::shared_ptr<const drone_task_interfaces::msg::GlobalPathWithGoal> &msg)
  {
    if (!have_odom_)
    {
      RCLCPP_WARN(node_->get_logger(), "Ignore global path before odometry is ready.");
      return;
    }
    if (msg->path.poses.empty())
    {
      RCLCPP_WARN(node_->get_logger(), "Ignore empty global path.");
      return;
    }

    // A valid global path is also the start trigger in REFENCE_PATH mode.
    // The previous waypoint action clears have_trigger_ before entering
    // WAIT_TARGET, so a later delivery goal must re-arm the FSM.
    have_trigger_ = true;
    init_pt_ = odom_pos_;

    std::vector<Eigen::Vector3d> waypoints;
    waypoints.reserve(msg->path.poses.size());
    for (const auto &pose : msg->path.poses)
    {
      Eigen::Vector3d pt(
          pose.pose.position.x,
          pose.pose.position.y,
          pose.pose.position.z);
      if ((pt - odom_pos_).norm() < 0.25)
      {
        continue;
      }
      if (!waypoints.empty() && (pt - waypoints.back()).norm() < 0.25)
      {
        continue;
      }
      waypoints.push_back(pt);
    }

    if (waypoints.empty())
    {
      const auto &last_pose = msg->path.poses.back().pose.position;
      waypoints.emplace_back(last_pose.x, last_pose.y, last_pose.z);
    }

    // Build typed wps_ from waypoints: intermediate=WP_NORMAL, last from message
    const uint8_t goal_type = msg->goal_type;
    const double dwell = msg->dwell_time;
    const double yaw = msg->yaw_deg;
    const uint8_t interrupt_mode = msg->interrupt_mode;

    std::vector<Waypoint> new_wps;
    new_wps.reserve(waypoints.size());
    for (size_t i = 0; i < waypoints.size(); i++)
    {
      Waypoint wp;
      wp.position = waypoints[i];
      wp.type = (i == waypoints.size() - 1) ? static_cast<WAYPOINT_TYPE>(goal_type) : WP_NORMAL;
      wp.dwell_time = (i == waypoints.size() - 1) ? dwell : 0.0;
      wp.yaw_deg = (i == waypoints.size() - 1) ? yaw : -1.0;
      new_wps.push_back(wp);
    }

    const bool had_waypoints = !wps_.empty();
    const bool mission_idle = (exec_state_ == WAIT_TARGET || !have_target_);

    if (interrupt_mode == 1) // INTERRUPT
    {
      wps_ = new_wps;
      current_wp_ = 0;
      final_goal_ = wps_.size() - 1;
      RCLCPP_INFO(node_->get_logger(), "INTERRUPT: reset wps_, %zu waypoints, final_goal=%d",
                  wps_.size(), final_goal_);
    }
    else // QUEUE
    {
      if (wps_.empty() || mission_idle)
      {
        wps_ = new_wps;
        current_wp_ = 0;
        RCLCPP_INFO(node_->get_logger(), "QUEUE while idle: reset stale waypoints.");
      }
      else
      {
        wps_.insert(wps_.end(), new_wps.begin(), new_wps.end());
      }
      final_goal_ = wps_.size() - 1;
      RCLCPP_INFO(node_->get_logger(), "QUEUE: appended %zu waypoints, current_wp=%d, final_goal=%d",
                  new_wps.size(), current_wp_, final_goal_);
    }

    // Display typed waypoints
    for (size_t i = 0; i < wps_.size(); i++)
    {
      Eigen::Vector4d color;
      switch (wps_[i].type)
      {
        case WP_NORMAL: color = Eigen::Vector4d(0, 0.5, 0.5, 1); break;
        case WP_PICKUP: color = Eigen::Vector4d(1, 0.5, 0, 1); break;
        case WP_PLACE:  color = Eigen::Vector4d(0, 1, 0, 1);   break;
        case WP_LAND:   color = Eigen::Vector4d(1, 0, 0, 1);   break;
      }
      visualization_->displayGoalPoint(wps_[i].position, color, 0.3, i);
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    if (odom_pos_(2) < 0.3 && !takeoff_hover_reached_)
    {
      init_pt_ = odom_pos_;
      pending_global_waypoints_ = waypoints;
      has_pending_global_path_ = true;
      need_takeoff_hover_ = true;
      if (!takeoff_request_sent_)
      {
        std_msgs::msg::UInt8 takeoff_msg;
        takeoff_msg.data = 0x01;
        drone_takeoff_pub_->publish(takeoff_msg);
        takeoff_request_sent_ = true;
        RCLCPP_INFO(node_->get_logger(), "Global path received on ground. TAKEOFF command published.");
      }
      RCLCPP_INFO(node_->get_logger(), "Global path cached. TAKEOFF_HOVER before planning.");
      changeFSMExecState(TAKEOFF_HOVER, "GLOBAL_PATH");
      return;
    }

    // Start immediately for INTERRUPT, the first goal, or a new goal received
    // while idle.  wps_ intentionally remains populated after a completed
    // pickup/place action, so !had_waypoints alone cannot identify an idle FSM.
    // When QUEUE arrives in WAIT_TARGET, current_wp_ already points at the first
    // newly appended waypoint.
    if (interrupt_mode == 1 || !had_waypoints || mission_idle)
    {
      RCLCPP_INFO(node_->get_logger(),
                  "Starting global path: interrupt=%u, first_goal=%d, idle=%d, current_wp=%d",
                  interrupt_mode, !had_waypoints, mission_idle, current_wp_);
      planNextWaypoint(wps_[current_wp_].position);
    }
  }

  void EGOReplanFSM::odometryCallback(const std::shared_ptr<const nav_msgs::msg::Odometry> &msg)
  {
    odom_pos_(0) = msg->pose.pose.position.x;
    odom_pos_(1) = msg->pose.pose.position.y;
    odom_pos_(2) = msg->pose.pose.position.z;

    odom_vel_(0) = msg->twist.twist.linear.x;
    odom_vel_(1) = msg->twist.twist.linear.y;
    odom_vel_(2) = msg->twist.twist.linear.z;

    // odom_acc_ = estimateAcc( msg );

    odom_orient_.w() = msg->pose.pose.orientation.w;
    odom_orient_.x() = msg->pose.pose.orientation.x;
    odom_orient_.y() = msg->pose.pose.orientation.y;
    odom_orient_.z() = msg->pose.pose.orientation.z;

    const auto &q = msg->pose.pose.orientation;
    const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    current_yaw_deg_ = std::atan2(siny_cosp, cosy_cosp) * 180.0 / M_PI;

    have_odom_ = true;
  }

  void EGOReplanFSM::BroadcastBsplineCallback(const std::shared_ptr<const traj_utils::msg::Bspline> &msg)
  {
    size_t id = msg->drone_id;
    if ((int)id == planner_manager_->pp_.drone_id)
      return;

    // if (abs((ros::Time::now() - msg->start_time).toSec()) > 0.25)
    rclcpp::Clock clock(RCL_SYSTEM_TIME);  // 确保使用当前节点的时间源
    auto msg_time = rclcpp::Time(msg->start_time, clock.get_clock_type());
    // RCLCPP_INFO(node_->get_logger(), "Clock type: %d", rclcpp::Clock().now().get_clock_type());
    // RCLCPP_INFO(node_->get_logger(), "Start time clock type: %d", rclcpp::Time(msg->start_time).get_clock_type());
    // RCLCPP_INFO(node_->get_logger(), "msg_time: %d", msg_time.get_clock_type());
    if (abs((rclcpp::Clock().now() - msg_time).seconds()) > 0.25)
    {
      // ROS_ERROR("Time difference is too large! Local - Remote Agent %d = %fs", msg->drone_id, (ros::Time::now() - msg->start_time).toSec());
      RCLCPP_ERROR(node_->get_logger(), "Time difference is too large! Local - Remote Agent %d = %fs",
                   msg->drone_id, (rclcpp::Clock().now() - msg_time).seconds());
      return;
    }

    // 路径缓冲区初始化
    if (planner_manager_->swarm_trajs_buf_.size() <= id)
    {
      for (size_t i = planner_manager_->swarm_trajs_buf_.size(); i <= id; i++)
      {
        OneTrajDataOfSwarm blank;
        blank.drone_id = -1;
        planner_manager_->swarm_trajs_buf_.push_back(blank);
      }
    }

    /* Test distance to the agent */
    Eigen::Vector3d cp0(msg->pos_pts[0].x, msg->pos_pts[0].y, msg->pos_pts[0].z);
    Eigen::Vector3d cp1(msg->pos_pts[1].x, msg->pos_pts[1].y, msg->pos_pts[1].z);
    Eigen::Vector3d cp2(msg->pos_pts[2].x, msg->pos_pts[2].y, msg->pos_pts[2].z);
    Eigen::Vector3d swarm_start_pt = (cp0 + 4 * cp1 + cp2) / 6;
    if ((swarm_start_pt - odom_pos_).norm() > planning_horizen_ * 4.0f / 3.0f)
    {
      planner_manager_->swarm_trajs_buf_[id].drone_id = -1;
      return; // if the current drone is too far to the received agent.
    }

    /* Store data */
    Eigen::MatrixXd pos_pts(3, msg->pos_pts.size());
    Eigen::VectorXd knots(msg->knots.size());
    for (size_t j = 0; j < msg->knots.size(); ++j)
    {
      knots(j) = msg->knots[j];
    }
    for (size_t j = 0; j < msg->pos_pts.size(); ++j)
    {
      pos_pts(0, j) = msg->pos_pts[j].x;
      pos_pts(1, j) = msg->pos_pts[j].y;
      pos_pts(2, j) = msg->pos_pts[j].z;
    }

    planner_manager_->swarm_trajs_buf_[id].drone_id = id;

    // 计算路径持续时间
    if (msg->order % 2)
    {
      double cutback = (double)msg->order / 2 + 1.5;
      planner_manager_->swarm_trajs_buf_[id].duration_ = msg->knots[msg->knots.size() - ceil(cutback)];
    }
    else
    {
      double cutback = (double)msg->order / 2 + 1.5;
      planner_manager_->swarm_trajs_buf_[id].duration_ = (msg->knots[msg->knots.size() - floor(cutback)] + msg->knots[msg->knots.size() - ceil(cutback)]) / 2;
    }

    // 生成bspline并存储
    UniformBspline pos_traj(pos_pts, msg->order, msg->knots[1] - msg->knots[0]);
    pos_traj.setKnot(knots);
    planner_manager_->swarm_trajs_buf_[id].position_traj_ = pos_traj;

    planner_manager_->swarm_trajs_buf_[id].start_pos_ = planner_manager_->swarm_trajs_buf_[id].position_traj_.evaluateDeBoorT(0);

    planner_manager_->swarm_trajs_buf_[id].start_time_ = msg->start_time;

    /* Check Collision */
    if (planner_manager_->checkCollision(id))
    {
      changeFSMExecState(REPLAN_TRAJ, "TRAJ_CHECK");
    }
  }

  void EGOReplanFSM::swarmTrajsCallback(const std::shared_ptr<const traj_utils::msg::MultiBsplines> &msg)
  {

    multi_bspline_msgs_buf_.traj.clear();
    multi_bspline_msgs_buf_ = *msg;

    if (!have_odom_)
    {
      RCLCPP_ERROR(node_->get_logger(), "swarmTrajsCallback(): no odom!, return.");
      return;
    }

    if ((int)msg->traj.size() != msg->drone_id_from + 1) // drone_id must start from 0
    {
      RCLCPP_ERROR(node_->get_logger(), "Wrong trajectory size!msg->traj.size()=%d, msg->drone_id_from+1=%d", (int)msg->traj.size(), msg->drone_id_from + 1);
      return;
    }

    if (msg->traj[0].order != 3) // only support B-spline order equals 3.
    {
      RCLCPP_ERROR(node_->get_logger(), "Only support B-spline order equals 3.");
      return;
    }

    // Step 1. receive the trajectories
    planner_manager_->swarm_trajs_buf_.clear();
    planner_manager_->swarm_trajs_buf_.resize(msg->traj.size());

    // 处理每条路径
    for (size_t i = 0; i < msg->traj.size(); i++)
    {

      Eigen::Vector3d cp0(msg->traj[i].pos_pts[0].x, msg->traj[i].pos_pts[0].y, msg->traj[i].pos_pts[0].z);
      Eigen::Vector3d cp1(msg->traj[i].pos_pts[1].x, msg->traj[i].pos_pts[1].y, msg->traj[i].pos_pts[1].z);
      Eigen::Vector3d cp2(msg->traj[i].pos_pts[2].x, msg->traj[i].pos_pts[2].y, msg->traj[i].pos_pts[2].z);
      Eigen::Vector3d swarm_start_pt = (cp0 + 4 * cp1 + cp2) / 6;
      if ((swarm_start_pt - odom_pos_).norm() > planning_horizen_ * 4.0f / 3.0f)
      {
        planner_manager_->swarm_trajs_buf_[i].drone_id = -1;
        continue;
      }

      // 存储路径控制点和节点
      Eigen::MatrixXd pos_pts(3, msg->traj[i].pos_pts.size());
      Eigen::VectorXd knots(msg->traj[i].knots.size());
      for (size_t j = 0; j < msg->traj[i].knots.size(); ++j)
      {
        knots(j) = msg->traj[i].knots[j];
      }
      for (size_t j = 0; j < msg->traj[i].pos_pts.size(); ++j)
      {
        pos_pts(0, j) = msg->traj[i].pos_pts[j].x;
        pos_pts(1, j) = msg->traj[i].pos_pts[j].y;
        pos_pts(2, j) = msg->traj[i].pos_pts[j].z;
      }

      planner_manager_->swarm_trajs_buf_[i].drone_id = i;

      // 计算路径持续时间
      if (msg->traj[i].order % 2)
      {
        double cutback = (double)msg->traj[i].order / 2 + 1.5;
        planner_manager_->swarm_trajs_buf_[i].duration_ = msg->traj[i].knots[msg->traj[i].knots.size() - ceil(cutback)];
      }
      else
      {
        double cutback = (double)msg->traj[i].order / 2 + 1.5;
        planner_manager_->swarm_trajs_buf_[i].duration_ = (msg->traj[i].knots[msg->traj[i].knots.size() - floor(cutback)] + msg->traj[i].knots[msg->traj[i].knots.size() - ceil(cutback)]) / 2;
      }

      // planner_manager_->swarm_trajs_buf_[i].position_traj_ =
      UniformBspline pos_traj(pos_pts, msg->traj[i].order, msg->traj[i].knots[1] - msg->traj[i].knots[0]);
      pos_traj.setKnot(knots);
      planner_manager_->swarm_trajs_buf_[i].position_traj_ = pos_traj;

      planner_manager_->swarm_trajs_buf_[i].start_pos_ = planner_manager_->swarm_trajs_buf_[i].position_traj_.evaluateDeBoorT(0);

      planner_manager_->swarm_trajs_buf_[i].start_time_ = msg->traj[i].start_time;
    }

    have_recv_pre_agent_ = true;
  }

  void EGOReplanFSM::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call)
  {
    // 若连续请求切换到同一状态，则累计调用次数；否则重置为 1。
    // 该计数用于区分“首次进入状态”与“状态内重复调用”的处理分支。
    if (new_state == exec_state_)
      continously_called_times_++;
    else
    {
      if (exec_state_ == TAKEOFF_HOVER)
        takeoff_hover_initialized_ = false;
      if (exec_state_ == LANDING)
      {
        landing_initialized_ = false;
        landing_hover_done_ = false;
      }
      if (exec_state_ == EXEC_WAYPOINT_ACTION)
        wp_action_initialized_ = false;

      continously_called_times_ = 1;
    }

    // 枚举状态到字符串的映射，便于打印可读日志。
    static string state_str[10] = {"INIT", "WAIT_TARGET", "TAKEOFF_HOVER", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EXEC_WAYPOINT_ACTION", "LANDING", "EMERGENCY_STOP", "SEQUENTIAL_START"};

    // 记录切换前状态，更新当前状态，并输出状态迁移来源。
    int pre_s = int(exec_state_);
    exec_state_ = new_state;
    cout << "[" + pos_call + "]: from " + state_str[pre_s] + " to " + state_str[int(new_state)] << endl;
  }

  std::pair<int, EGOReplanFSM::FSM_EXEC_STATE> EGOReplanFSM::timesOfConsecutiveStateCalls()
  {
    return std::pair<int, FSM_EXEC_STATE>(continously_called_times_, exec_state_);
  }

  void EGOReplanFSM::printFSMExecState()
  {
    static string state_str[10] = {"INIT", "WAIT_TARGET", "TAKEOFF_HOVER", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EXEC_WAYPOINT_ACTION", "LANDING", "EMERGENCY_STOP", "SEQUENTIAL_START"};

    cout << "[FSM]: state: " + state_str[int(exec_state_)] << endl;
  }

  void EGOReplanFSM::execFSMCallback()
  {
    // 先暂停当前周期定时器，避免本次回调执行时间过长导致重入。
    // 在函数末尾会统一 reset() 重新启动下一周期。
    exec_timer_->cancel(); // To avoid blockage

    // 低频打印状态信息（每 100 次回调打印一次），用于在线调试 FSM 是否卡住。
    // exec_timer_ 周期是 10ms，因此 100 次约等于 1s。
    static int fsm_num = 0;
    fsm_num++;
    if (fsm_num == 100)
    {
      printFSMExecState();
      if (!have_odom_)
        cout << "no odom." << endl;
      if (!have_target_)
        cout << "wait for goal or trigger." << endl;
      fsm_num = 0;
    }

    // 主状态机：根据当前 exec_state_ 决定是否生成轨迹、重规划或触发急停。
    switch (exec_state_)
    {
    case INIT:
    {
      // 初始化状态只等待里程计；未收到 odom 时不进入后续流程。
      if (!have_odom_)
      {
        goto force_return;
      }
      // 收到 odom 后进入待目标状态。
      changeFSMExecState(WAIT_TARGET, "FSM");
      break;
    }

    case WAIT_TARGET:
    {
      // 等待目标与触发信号同时就绪。
      // have_target_ 表示已有可用目标，have_trigger_ 常用于实机触发保护。
      if(!have_target_ && have_hover_target_)
      {
          publishHoverTargetFromLastWaypoint();
          publishControlMode(1); // HOVER
      }
      if (!have_target_ || !have_trigger_)
        goto force_return;
      else
      {
        publishHoverTargetFromLastWaypoint();
        // 条件满足后进入编队顺序起飞阶段。
        changeFSMExecState(SEQUENTIAL_START, "FSM");
      }
      break;
    }

    case TAKEOFF_HOVER:
    {
      // PID-controlled ascent to hover altitude, then transition to normal flight.
      if (!takeoff_hover_initialized_)
      {
        takeoff_hover_initialized_ = true;
        publishControlMode(1); // HOVER_PID
        takeoff_hover_start_x_ = odom_pos_(0);
        takeoff_hover_start_y_ = odom_pos_(1);
        publishPIDTarget(takeoff_hover_start_x_, takeoff_hover_start_y_, takeoff_hover_altitude_, 0.0);
        takeoff_hover_stable_count_ = 0;
        takeoff_hover_reached_ = false;
        RCLCPP_INFO(node_->get_logger(), "TAKEOFF_HOVER: ascending to %.1fm", takeoff_hover_altitude_);
      }

      // Publish PID target every cycle with fixed XY to prevent drift
      publishPIDTarget(takeoff_hover_start_x_, takeoff_hover_start_y_, takeoff_hover_altitude_, 0.0);

      // Check if hover altitude reached and stable
      if (fabs(odom_pos_(2) - takeoff_hover_altitude_) < 0.15 &&
          odom_vel_.norm() < 0.15)
      {
        takeoff_hover_stable_count_++;
      }
      else
      {
        takeoff_hover_stable_count_ = 0;
      }

      if (takeoff_hover_stable_count_ >= takeoff_hover_stable_thresh_)
      {
        takeoff_hover_reached_ = true;
        publishControlMode(0); // TRACK_TRAJ
        RCLCPP_INFO(node_->get_logger(), "TAKEOFF_HOVER: reached %.1fm, starting mission", takeoff_hover_altitude_);

        // planNextWaypoint generates global trajectory and transitions to GEN_NEW_TRAJ
        if (target_type_ == TARGET_TYPE::MANUAL_TARGET && need_takeoff_hover_)
        {
          need_takeoff_hover_ = false;
          planNextWaypoint(pending_goal_pt_);
        }
        else if (target_type_ == TARGET_TYPE::PRESET_TARGET)
        {
          planNextWaypoint(wps_[0].position);
        }
        else if (target_type_ == TARGET_TYPE::REFENCE_PATH && has_pending_global_path_)
        {
          need_takeoff_hover_ = false;
          has_pending_global_path_ = false;
          pending_global_waypoints_.clear();
          planNextWaypoint(wps_[current_wp_].position);
        }
      }
      break;
    }

    case SEQUENTIAL_START: // for swarm
    {
      // 编队顺序启动策略：
      // 1) drone_id <= 0 直接允许启动（领机/单机）
      // 2) drone_id >= 1 需先收到前序无人机轨迹 have_recv_pre_agent_
      if (planner_manager_->pp_.drone_id <= 0 || (planner_manager_->pp_.drone_id >= 1 && have_recv_pre_agent_))
      {
        if (have_odom_ && have_target_ && have_trigger_)
        {
          // 从全局轨迹初始化局部轨迹，最多尝试 10 次。
          bool success = planFromGlobalTraj(10); // zx-todo
          if (success)
          {
            // 进入执行态，并将首条轨迹发布给编队链路（startup_pub=true）。
            changeFSMExecState(EXEC_TRAJ, "FSM");

            publishSwarmTrajs(true);
          }
          else
          {
            // 失败则保持在顺序启动状态，下一周期继续尝试。
            RCLCPP_ERROR(node_->get_logger(), "Failed to generate the first trajectory!!!");
            changeFSMExecState(SEQUENTIAL_START, "FSM");
          }
        }
        else
        {
          RCLCPP_ERROR(node_->get_logger(), "No odom or no target! have_odom_=%d, have_target_=%d", have_odom_, have_target_);
        }
      }

      break;
    }

    case GEN_NEW_TRAJ:
    {

      // 新目标触发后的首次局部轨迹生成。
      bool success = planFromGlobalTraj(10); // zx-todo
      if (success)
      {
        publishHoverTargetFromLastWaypoint();
        changeFSMExecState(EXEC_TRAJ, "FSM");
        publishControlMode(0); // TRACK_TRAJ
        // 允许 EMERGENCY_STOP 状态中执行一次真正的急停轨迹下发。
        flag_escape_emergency_ = true;
        publishSwarmTrajs(false);
      }
      else
      {
        // 若失败原因是已经接近局部/最终目标，则按到达目标处理，否则保持当前状态并重试。
        if (!handleCloseToGoalPlanningFailure())
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
      }
      break;
    }

    case REPLAN_TRAJ:
    {

      // 基于当前已执行轨迹的时刻点进行滚动重规划。
      if (planFromCurrentTraj(1))
      {
        publishHoverTargetFromLastWaypoint();
        changeFSMExecState(EXEC_TRAJ, "FSM");
        publishControlMode(0); // TRACK_TRAJ
        publishSwarmTrajs(false);
      }
      else
      {
        if (!handleCloseToGoalPlanningFailure())
        {
          // 本次重规划失败，维持 REPLAN_TRAJ 等下一周期继续尝试。
          changeFSMExecState(REPLAN_TRAJ, "FSM");
        }
      }

      break;
    }

    case EXEC_TRAJ:
    {
      // 执行态：评估当前轨迹推进时间，按条件决定是否切换航点、重规划或结束任务。
      LocalTrajData *info = &planner_manager_->local_data_;
      rclcpp::Time time_now = rclcpp::Clock().now();
      double t_cur = (time_now - info->start_time_).seconds();
      // 防止数值越界，限制 t_cur 不超过轨迹时长。
      t_cur = std::min(info->duration_, t_cur);

      Eigen::Vector3d pos = info->position_traj_.evaluateDeBoorT(t_cur);

      // 航点推进：PRESET_TARGET 或 REFENCE_PATH 模式下，到达当前航点后切换到下一个。
      if ((target_type_ == TARGET_TYPE::PRESET_TARGET || target_type_ == TARGET_TYPE::REFENCE_PATH) &&
          (current_wp_ <= final_goal_) &&
          (end_pt_ - pos).norm() < no_replan_thresh_)
      {
        if (wps_[current_wp_].type != WP_NORMAL)
        {
          changeFSMExecState(EXEC_WAYPOINT_ACTION, "FSM");
          goto force_return;
        }
        current_wp_++;
        planNextWaypoint(wps_[current_wp_].position);
      }
      // 局部目标与全局终点几乎一致，说明已经在全局任务末端附近。
      else if ((local_target_pt_ - end_pt_).norm() < 1e-3) // close to the global target
      {
        // 轨迹执行完毕：清除目标/触发，回到 WAIT_TARGET。
        if (t_cur > info->duration_ - 1e-2)
        {
          have_target_ = false;
          have_trigger_ = false;

          if ((target_type_ == TARGET_TYPE::PRESET_TARGET || target_type_ == TARGET_TYPE::REFENCE_PATH) &&
              current_wp_ == final_goal_ &&
              wps_[current_wp_].type == WP_LAND)
          {
            changeFSMExecState(LANDING, "FSM");
            goto force_return;
          }

          changeFSMExecState(WAIT_TARGET, "FSM");
          goto force_return;
        }
        // 未执行完但与终点偏差较大，且到达重规划阈值时间，则触发重规划。
        else if ((end_pt_ - pos).norm() > no_replan_thresh_ && t_cur > replan_thresh_)
        {
          changeFSMExecState(REPLAN_TRAJ, "FSM");
        }
      }
      // 一般执行过程中，只要超过重规划时间阈值就周期性重规划。
      else if (t_cur > replan_thresh_)
      {
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }

      break;
    }

    case EXEC_WAYPOINT_ACTION:
    {
      Waypoint &wp = wps_[current_wp_];

      if (!wp_action_initialized_)
      {
        
        wp_action_initialized_ = true;

        if (wp.type == WP_LAND)
        {
          changeFSMExecState(LANDING, "FSM");
          goto force_return;
        }

        em_cmd_sent_ = false;
        descend_hold_xy_initialized_ = false;
        descend_derivative_initialized_ = false;
        last_descend_height_error_cm_ = 0.0;
        actuate_hold_initialized_ = false;

        if (wp.type == WP_PICKUP)
        {
          // PICKUP with vision: full 5-phase flow
          wp_action_phase_ = PHASE_HOVER_DETECT;
          dual_verified_ = 0;

          auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
          request->data = true;
          if (camera_enable_client_->wait_for_service(std::chrono::seconds(2))) {
            camera_enable_client_->async_send_request(request);
            RCLCPP_INFO(node_->get_logger(), "WP%d: camera/enable requested", current_wp_);
          } else {
            RCLCPP_WARN(node_->get_logger(), "WP%d: camera/enable service not available", current_wp_);
          }

          publishControlMode(1); // HOVER_PID
          publishPIDTarget(wp.position(0), wp.position(1), wp.position(2),
                           (wp.yaw_deg > -0.5 ? wp.yaw_deg : current_yaw_deg_));
          RCLCPP_INFO(node_->get_logger(), "WP%d: PHASE_HOVER_DETECT", current_wp_);
        }
        else if(wp.type == WP_PLACE)
        {
          // WP_PLACE or PICKUP without vision: skip directly to DESCEND
          wp_action_phase_ = PHASE_HOVER_DETECT;
          publishControlMode(1); 
          publishPIDTarget(wp.position(0), wp.position(1), wp.position(2),
                           (wp.yaw_deg > -0.5 ? wp.yaw_deg : current_yaw_deg_));
          RCLCPP_INFO(node_->get_logger(), "WP%d: skip vision, entering PHASE_HOVER_DETECT", current_wp_);
        }
        phase_start_time_ = node_->now();
      }

      double phase_elapsed = (node_->now() - phase_start_time_).seconds();

      // ========== PHASE_HOVER_DETECT ==========
      if (wp_action_phase_ == PHASE_HOVER_DETECT)
      {
        publishPIDTarget(wp.position(0), wp.position(1), wp.position(2),
                         (wp.yaw_deg > -0.5 ? wp.yaw_deg : current_yaw_deg_));
        if(wp.type == WP_PICKUP)
        {
          // Gate on dual_validator/verified (only published when target detected)
          if (dual_verified_ > 0)
          {
            RCLCPP_INFO(node_->get_logger(), "WP%d: vision verified, entering PHASE_FINE_ALIGN", current_wp_);
            wp_action_phase_ = PHASE_FINE_ALIGN;
            phase_start_time_ = node_->now();
            fine_align_stable_count_ = 0;
          }
          else if (phase_elapsed >= fine_align_timeout_)
          {
            RCLCPP_WARN(node_->get_logger(), "WP%d: vision timeout, skipping fine align", current_wp_);
            wp_action_phase_ = PHASE_DESCEND;
            phase_start_time_ = node_->now();
          }
        }else if(wp.type == WP_PLACE)
        {
          if(phase_elapsed >= 3.0)
          {
            wp_action_phase_ = PHASE_DESCEND;
            publishControlMode(3);
            phase_start_time_ = node_->now();
          }

        }
      }

      // ========== PHASE_FINE_ALIGN ==========
      if (wp_action_phase_ == PHASE_FINE_ALIGN)
      {
        publishControlMode(3); // VISION_GUIDED

        quadrotor_msgs::msg::PositionCommand pos_cmd = vision_pid_->processControl(0.01);

        // Body-frame velocity from VisionPIDController, Z = 0 during fine align
        // Axis mapping: drone X = image X (same), drone Y = -image Y (opposite)
        // Already handled inside VisionPIDController::processControl
        Eigen::Vector3d vel_body(pos_cmd.velocity.x, pos_cmd.velocity.y, 0.0);
        
        publishVisionPositionCmd(vel_body, 0.0);

        // Check pixel error (target center vs image center)
        if (vision_pid_->hasTarget())
        {
          double px_err_x = static_cast<double>(vision_pid_->getTargetCx()) - vision_pid_->getImageCx();
          double px_err_y = static_cast<double>(vision_pid_->getTargetCy()) - vision_pid_->getImageCy();
          double px_dist = std::sqrt(px_err_x * px_err_x + px_err_y * px_err_y);

          if (px_dist < fine_align_xy_thresh_)
          {
            fine_align_stable_count_++;
            if (fine_align_stable_count_ >= fine_align_stable_thresh_)
            {
              RCLCPP_INFO(node_->get_logger(),
                          "WP%d: fine align stable %d/%d (err=%.1f px), entering PHASE_DESCEND",
                          current_wp_, fine_align_stable_count_, fine_align_stable_thresh_, px_dist);
              wp_action_phase_ = PHASE_DESCEND;
              phase_start_time_ = node_->now();
              fine_align_stable_count_ = 0;
            }
            else
            {
              RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 500,
                                   "WP%d: fine align stable %d/%d (err=%.1f px)",
                                   current_wp_, fine_align_stable_count_, fine_align_stable_thresh_, px_dist);
            }
          }
          else if (px_dist >= fine_align_reset_thresh_)
          {
            fine_align_stable_count_ = 0;
          }
        }
        else
        {
          fine_align_stable_count_ = 0;
        }

        if (phase_elapsed >= fine_align_timeout_)
        {
          RCLCPP_WARN(node_->get_logger(), "WP%d: fine align timeout", current_wp_);
          wp_action_phase_ = PHASE_DESCEND;
          phase_start_time_ = node_->now();
          fine_align_stable_count_ = 0;
        }
      }

      // ========== PHASE_DESCEND ==========
      if (wp_action_phase_ == PHASE_DESCEND)
      {

        if (!descend_hold_xy_initialized_)
        {
          publishControlMode(3); // VISION_GUIDED

          target_z = descend_target_z_pickup_;
          if (wp.type == WP_PLACE)
            target_z = descend_target_z_place_;

          descend_hold_xy_ = odom_pos_.head<2>();
          descend_hold_xy_initialized_ = true;
          RCLCPP_INFO(node_->get_logger(), "WP%d: PHASE_DESCEND XY hold at (%.3f, %.3f)",
                      current_wp_, descend_hold_xy_.x(), descend_hold_xy_.y());
        }

        if (!em_cmd_sent_)
        {
          if (wp.type == WP_PICKUP)
          {
            em_cmd_sent_ = true;
            traj_utils::msg::ElectromagnetCmd em_cmd;
            em_cmd.header.stamp = node_->now();

            em_cmd.enable = true;
            electromagnet_pub_->publish(em_cmd);
            RCLCPP_INFO(node_->get_logger(), "WP%d PICKUP: electromagnet ON", current_wp_);
          }
        }

        const double target_height_cm = target_z * 100.0;
        const double height_error_cm = target_height_cm - current_height_cm_;
        double d_error_cm = 0.0;
        if (descend_derivative_initialized_)
        {
          d_error_cm = height_error_cm - last_descend_height_error_cm_;
        }
        else
        {
          descend_derivative_initialized_ = true;
        }
        last_descend_height_error_cm_ = height_error_cm;

        const double p_term = descend_kp_ * height_error_cm;
        const double d_term = std::clamp(descend_kd_ * d_error_cm, -0.03, 0.03);
        const double vel_z = std::clamp(p_term + d_term, -descend_speed_, 0.0);

        Eigen::Vector3d vel_body = calculateXyHoldVelocityBody(descend_hold_xy_);
        publishVisionPositionCmd(vel_body, vel_z);

        if (current_height_cm_ > 0 && current_height_cm_ <= static_cast<int16_t>(target_height_cm + descend_z_thresh_))
        {
          RCLCPP_INFO(node_->get_logger(), "WP%d: target height reached (%d cm)", current_wp_, current_height_cm_);
          wp_action_phase_ = PHASE_ACTUATE;
          descend_derivative_initialized_ = false;
          phase_start_time_ = node_->now();
        }

      }

      // ========== PHASE_ACTUATE ==========
      if (wp_action_phase_ == PHASE_ACTUATE)
      {
        if (!actuate_hold_initialized_)
        {
          actuate_hold_xy_ = descend_hold_xy_;
          actuate_hold_height_cm_ = current_height_cm_;
          actuate_hold_initialized_ = true;
          descend_derivative_initialized_ = false;
          last_descend_height_error_cm_ = 0.0;
          RCLCPP_INFO(node_->get_logger(), "WP%d: PHASE_ACTUATE XYZ hold at (%.3f, %.3f, %.1fcm)",
                      current_wp_, actuate_hold_xy_.x(), actuate_hold_xy_.y(), actuate_hold_height_cm_);
        }

        if (!em_cmd_sent_)
        {
          em_cmd_sent_ = true;

          traj_utils::msg::ElectromagnetCmd em_cmd;
          em_cmd.header.stamp = node_->now();

          if (wp.type == WP_PICKUP)
          {
            em_cmd.enable = true;
            electromagnet_pub_->publish(em_cmd);
            RCLCPP_INFO(node_->get_logger(), "WP%d PICKUP: electromagnet ON", current_wp_);
          }
          else if (wp.type == WP_PLACE)
          {
            em_cmd.enable = false;
            electromagnet_pub_->publish(em_cmd);
            RCLCPP_INFO(node_->get_logger(), "WP%d PLACE: electromagnet OFF", current_wp_);
          }
        }

        const Eigen::Vector3d vel_body = calculateXyHoldVelocityBody(actuate_hold_xy_);

        const double height_error_cm = actuate_hold_height_cm_ - current_height_cm_;
        double d_error_cm = 0.0;
        if (descend_derivative_initialized_)
        {
          d_error_cm = height_error_cm - last_descend_height_error_cm_;
        }
        else
        {
          descend_derivative_initialized_ = true;
        }
        last_descend_height_error_cm_ = height_error_cm;

        const double p_term = descend_kp_ * height_error_cm;
        const double d_term = std::clamp(descend_kd_ * d_error_cm, -0.03, 0.03);
        const double vel_z = std::clamp(p_term + d_term, -descend_speed_, descend_speed_);

        publishVisionPositionCmd(vel_body, vel_z);

        const double actuate_elapsed = (node_->now() - phase_start_time_).seconds();

        if (em_cmd_sent_ )
        {
          if(wp.type == WP_PICKUP)
          {
            if(actuate_elapsed >= 5.0)
            {
              wp_action_phase_ = PHASE_RISE;
              descend_derivative_initialized_ = false;
              phase_start_time_ = node_->now();
              RCLCPP_INFO(node_->get_logger(), "WP%d: PHASE_RISE to %.2fm at %.2f m/s",
              current_wp_, rise_target_height_, rise_speed_);
            }
          }else if(wp.type == WP_PLACE)
          {
            if(actuate_elapsed >= 3.0)
            {
              wp_action_phase_ = PHASE_RISE;
              descend_derivative_initialized_ = false;
              phase_start_time_ = node_->now();
              RCLCPP_INFO(node_->get_logger(), "WP%d: PHASE_RISE to %.2fm at %.2f m/s",
              current_wp_, rise_target_height_, rise_speed_);
            }
          }
        }
      }

      // ========== PHASE_RISE ==========
      if (wp_action_phase_ == PHASE_RISE)
      {
        publishControlMode(3); // VISION_GUIDED

        Eigen::Vector3d vel_body(0.0, 0.0, 0.0);
        publishVisionPositionCmd(vel_body, rise_speed_);

        if (current_height_cm_ > 0 && current_height_cm_ >= static_cast<int16_t>(rise_target_height_ * 100.0 - 0.0))
        {
          RCLCPP_INFO(node_->get_logger(), "WP%d: rise complete (%d cm)", current_wp_, current_height_cm_);
          wp_action_phase_ = PHASE_CONFIRM;
          phase_start_time_ = node_->now();
        }
      }

      // ========== PHASE_CONFIRM ==========
      if (wp_action_phase_ == PHASE_CONFIRM)
      {
        // Close camera
        {
          auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
          request->data = false;
          camera_enable_client_->async_send_request(request);
          RCLCPP_INFO(node_->get_logger(), "WP%d: camera/enable(false) sent", current_wp_);
        }

        publishControlMode(0); // TRACK_TRAJ
        current_wp_++;
        if (current_wp_ <= final_goal_)
        {
          planNextWaypoint(wps_[current_wp_].position);
        }
        else
        {
          have_target_ = false;
          have_trigger_ = false;
          changeFSMExecState(WAIT_TARGET, "FSM");
        }
      }
      break;
    }

    case LANDING:
    {
      // Phase 1: First entry — save position, begin hover at current altitude
      if (!landing_initialized_)
      {
        publishControlMode(1); // HOVER_PID
        landing_start_time_ = node_->now();
        landing_stable_count_ = 0;
        landing_lock_sent_ = false;
        landing_start_x_ = wps_[current_wp_].position(0);
        landing_start_y_ = wps_[current_wp_].position(1);
        landing_hover_target_z_ = wps_[current_wp_].position(2);
        landing_hover_done_ = false;
        landing_initialized_ = true;
        landing_prev_vel_z_ = odom_vel_(2);
        RCLCPP_INFO(node_->get_logger(),
            "LANDING: hovering at %.2fm for %.1fs before descent",
            landing_hover_target_z_, landing_hover_duration_);
      }

      // Phase 2: Hover at current altitude for landing_hover_duration_ seconds
      if (!landing_hover_done_)
      {
        publishPIDTarget(landing_start_x_, landing_start_y_,
                         landing_hover_target_z_, current_yaw_deg_);

        double hover_elapsed = (node_->now() - landing_start_time_).seconds();
        if (hover_elapsed >= landing_hover_duration_)
        {
          landing_hover_done_ = true;
          landing_target_z_ = landing_hover_target_z_;
          landing_start_z_ = landing_hover_target_z_;
          landing_start_time_ = node_->now();
          landing_stable_count_ = 0;
          landing_prev_vel_z_ = odom_vel_(2);
          RCLCPP_INFO(node_->get_logger(),
              "LANDING: hover complete, descending at %.2f m/s from %.2fm",
              landing_descent_speed_, landing_start_z_);
        }
        break;
      }

      // Phase 3: Constant-velocity descent — time-based target, no lower limit
      double descent_elapsed = (node_->now() - landing_start_time_).seconds();
      landing_target_z_ = landing_start_z_ - descent_elapsed * landing_descent_speed_;
      publishPIDTarget(landing_start_x_, landing_start_y_,
                       landing_target_z_, current_yaw_deg_);

      // Phase 4: Touchdown detection — height precondition + velocity/accel anomaly
      if (!landing_lock_sent_)
      {
        double acc_z = (odom_vel_(2) - landing_prev_vel_z_) / 0.01;
        landing_prev_vel_z_ = odom_vel_(2);

        bool below_height = odom_pos_(2) < landing_touchdown_height_;
        bool vel_decrease = std::abs(odom_vel_(2)) < landing_touchdown_vel_thresh_;
        bool acc_spike = acc_z > landing_touchdown_acc_thresh_;

        if (below_height && vel_decrease && acc_spike)
        {
          if (odom_vel_.norm() < landing_touchdown_vel_thresh_)
            landing_stable_count_++;
          else
            landing_stable_count_ = 0;
        }
        else
        {
          landing_stable_count_ = 0;
        }

        if (landing_stable_count_ >= landing_stable_thresh_)
        {
          std_msgs::msg::UInt8 lock_msg;
          lock_msg.data = 0x02;
          drone_lock_pub_->publish(lock_msg);
          landing_lock_sent_ = true;

          RCLCPP_INFO(node_->get_logger(),
              "LANDING complete: touchdown at Z=%.2fm, lock sent.", odom_pos_(2));

          wps_.clear();
          current_wp_ = 0;
          final_goal_ = 0;
          takeoff_hover_reached_ = false;
          need_takeoff_hover_ = false;
          takeoff_request_sent_ = false;
          has_pending_global_path_ = false;

          have_target_ = false;
          have_trigger_ = false;
          have_hover_target_ = false;
          changeFSMExecState(WAIT_TARGET, "FSM");
          goto force_return;
        }
      }

      // Timeout protection (counts from descent start)
      double elapsed = (node_->now() - landing_start_time_).seconds();
      if (elapsed > landing_timeout_)
      {
        RCLCPP_ERROR(node_->get_logger(), "LANDING timeout after %.1fs, emergency stop!", elapsed);
        changeFSMExecState(EMERGENCY_STOP, "FSM");
      }
      break;
    }

    case EMERGENCY_STOP:
    {
      publishControlMode(2); // EMERGENCY

      // 急停态：第一次进入时下发急停轨迹；后续等待速度降低后尝试恢复规划。
      if (flag_escape_emergency_) // Avoiding repeated calls
      {
        callEmergencyStop(odom_pos_);
      }
      else
      {
        // 若允许 fail-safe 且速度已接近静止，则重新尝试生成新轨迹。
        if (enable_fail_safe_ && odom_vel_.norm() < 0.1)
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
      }

      // 清掉一次性标志，避免重复发送急停轨迹。
      flag_escape_emergency_ = false;
      break;
    }
    }

    // 发布运行状态数据（用于显示/调试）。
    data_disp_.header.stamp = rclcpp::Clock().now();
    data_disp_pub_->publish(data_disp_);

  force_return:;
    // 统一恢复执行定时器，确保 FSM 下一周期继续运行。
    // 这里使用 reset() 而不是重建 timer，开销更小。
    // exec_timer_.start();
    if (exec_timer_ && exec_timer_->is_canceled())
    {
      // 取消状态下无需重新创建，可以复用现有计时器
      exec_timer_->reset();
    }
  }

  bool EGOReplanFSM::planFromGlobalTraj(const int trial_times /*=1*/) // zx-todo
  {
    start_pt_ = odom_pos_;
    start_vel_ = odom_vel_;
    start_acc_.setZero();

    bool flag_random_poly_init;
    if (timesOfConsecutiveStateCalls().first == 1)
      flag_random_poly_init = false;
    else
      flag_random_poly_init = true;

    for (int i = 0; i < trial_times; i++)
    {
      if (callReboundReplan(true, flag_random_poly_init))
      {
        return true;
      }
    }
    return false;
  }

  bool EGOReplanFSM::planFromCurrentTraj(const int trial_times /*=1*/)
  {

    LocalTrajData *info = &planner_manager_->local_data_;
    // ros::Time time_now = ros::Time::now();
    auto time_now = rclcpp::Clock().now();
    // double t_cur = (time_now - info->start_time_).toSec();
    double t_cur = (time_now - info->start_time_).seconds();

    start_pt_ = info->position_traj_.evaluateDeBoorT(t_cur);
    start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
    start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);

    bool success = callReboundReplan(false, false);

    if (!success)
    {
      success = callReboundReplan(true, false);
      if (!success)
      {
        for (int i = 0; i < trial_times; i++)
        {
          success = callReboundReplan(true, true);
          if (success)
            break;
        }
        if (!success)
        {
          return false;
        }
      }
    }

    return true;
  }

  bool EGOReplanFSM::handleCloseToGoalPlanningFailure()
  {
    const bool close_to_local_target = (start_pt_ - local_target_pt_).norm() < 0.2;
    const bool valid_no_replan_thresh = no_replan_thresh_ > 0.0;
    const bool close_to_end =
        valid_no_replan_thresh &&
        ((start_pt_ - end_pt_).norm() < no_replan_thresh_ ||
         (odom_pos_ - end_pt_).norm() < no_replan_thresh_);

    if (!close_to_local_target && !close_to_end)
      return false;

    publishHoverTargetFromLastWaypoint();
    publishControlMode(1); // HOVER

    const bool typed_waypoint_mode =
        target_type_ == TARGET_TYPE::PRESET_TARGET ||
        target_type_ == TARGET_TYPE::REFENCE_PATH;
    const bool has_current_waypoint =
        typed_waypoint_mode &&
        current_wp_ >= 0 &&
        current_wp_ <= final_goal_ &&
        current_wp_ < static_cast<int>(wps_.size());

    if (has_current_waypoint && wps_[current_wp_].type != WP_NORMAL)
    {
      if (wps_[current_wp_].type == WP_LAND)
        changeFSMExecState(LANDING, "FSM");
      else
        changeFSMExecState(EXEC_WAYPOINT_ACTION, "FSM");
      return true;
    }

    if (has_current_waypoint && current_wp_ < final_goal_)
    {
      current_wp_++;
      planNextWaypoint(wps_[current_wp_].position);
      return true;
    }

    have_target_ = false;
    have_trigger_ = false;
    changeFSMExecState(WAIT_TARGET, "FSM");
    return true;
  }

  void EGOReplanFSM::checkCollisionCallback()
  {

    LocalTrajData *info = &planner_manager_->local_data_;
    auto map = planner_manager_->grid_map_;
    
    if (exec_state_ == WAIT_TARGET ||
        exec_state_ == TAKEOFF_HOVER ||
        exec_state_ == EXEC_WAYPOINT_ACTION ||
        exec_state_ == LANDING ||
        info->start_time_.seconds() < 1e-5)
      return;

    /* ---------- check lost of depth ---------- */
    if (map->getOdomDepthTimeout())
    {
      RCLCPP_ERROR(node_->get_logger(), "Depth Lost! EMERGENCY_STOP");

      enable_fail_safe_ = false;
      changeFSMExecState(EMERGENCY_STOP, "SAFETY");
    }

    /* ---------- check trajectory ---------- */
    constexpr double time_step = 0.01;
    // double t_cur = (ros::Time::now() - info->start_time_).toSec();
    double t_cur = (rclcpp::Clock().now() - info->start_time_).seconds();

    Eigen::Vector3d p_cur = info->position_traj_.evaluateDeBoorT(t_cur);
    const double CLEARANCE = 1.0 * planner_manager_->getSwarmClearance();
    // double t_cur_global = ros::Time::now().toSec();
    double t_cur_global = rclcpp::Clock().now().seconds();

    double t_2_3 = info->duration_ * 2 / 3;
    for (double t = t_cur; t < info->duration_; t += time_step)
    {
      if (t_cur < t_2_3 && t >= t_2_3) // If t_cur < t_2_3, only the first 2/3 partition of the trajectory is considered valid and will get checked.
        break;

      bool occ = false;
      occ |= map->getInflateOccupancy(info->position_traj_.evaluateDeBoorT(t));

      for (size_t id = 0; id < planner_manager_->swarm_trajs_buf_.size(); id++)
      {
        if ((planner_manager_->swarm_trajs_buf_.at(id).drone_id != (int)id) || (planner_manager_->swarm_trajs_buf_.at(id).drone_id == planner_manager_->pp_.drone_id))
        {
          continue;
        }

        double t_X = t_cur_global - planner_manager_->swarm_trajs_buf_.at(id).start_time_.seconds();
        Eigen::Vector3d swarm_pridicted = planner_manager_->swarm_trajs_buf_.at(id).position_traj_.evaluateDeBoorT(t_X);
        double dist = (p_cur - swarm_pridicted).norm();

        if (dist < CLEARANCE)
        {
          occ = true;
          break;
        }
      }

      if (occ)
      {

        if (planFromCurrentTraj()) // Make a chance
        {
          changeFSMExecState(EXEC_TRAJ, "SAFETY");
          publishSwarmTrajs(false);
          return;
        }
        else
        {
          if (t - t_cur < emergency_time_) // 0.8s of emergency time
          {
            RCLCPP_WARN(node_->get_logger(), "Suddenly discovered obstacles. emergency stop! time=%f", t - t_cur);

            changeFSMExecState(EMERGENCY_STOP, "SAFETY");
          }
          else
          {
            RCLCPP_WARN(node_->get_logger(), "current traj in collision, replan.");
            changeFSMExecState(REPLAN_TRAJ, "SAFETY");
          }
          return;
        }
        break;
      }
    }
  }

  bool EGOReplanFSM::callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj)
  {

    getLocalTarget();

    bool plan_and_refine_success =
        planner_manager_->reboundReplan(start_pt_, start_vel_, start_acc_, local_target_pt_, local_target_vel_, (have_new_target_ || flag_use_poly_init), flag_randomPolyTraj);
    have_new_target_ = false;

    cout << "refine_success=" << plan_and_refine_success << endl;

    if (plan_and_refine_success)
    {

      auto info = &planner_manager_->local_data_;

      traj_utils::msg::Bspline bspline;
      bspline.order = 3;
      bspline.start_time = info->start_time_;
      bspline.traj_id = info->traj_id_;

      Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
      bspline.pos_pts.reserve(pos_pts.cols());
      for (int i = 0; i < pos_pts.cols(); ++i)
      {
        geometry_msgs::msg::Point pt;
        pt.x = pos_pts(0, i);
        pt.y = pos_pts(1, i);
        pt.z = pos_pts(2, i);
        bspline.pos_pts.push_back(pt);
      }

      Eigen::VectorXd knots = info->position_traj_.getKnot();

      bspline.knots.reserve(knots.rows());
      for (int i = 0; i < knots.rows(); ++i)
      {
        bspline.knots.push_back(knots(i));
      }

      /* 1. publish traj to traj_server */
      bspline_pub_->publish(bspline);

      /* 2. publish traj to the next drone of swarm */

      /* 3. publish traj for visualization */
      visualization_->displayOptimalList(info->position_traj_.get_control_points(), 0);
    }

    return plan_and_refine_success;
  }

  void EGOReplanFSM::publishSwarmTrajs(bool startup_pub)
  {
    // 读取当前本机的最新局部轨迹，用于封装并发布 B-spline 消息。
    auto info = &planner_manager_->local_data_;

    // 组装本机轨迹消息：阶数、起始时刻、无人机 ID、轨迹 ID。
    traj_utils::msg::Bspline bspline;
    bspline.order = 3;
    bspline.start_time = info->start_time_;
    bspline.drone_id = planner_manager_->pp_.drone_id;
    bspline.traj_id = info->traj_id_;

    // 将控制点矩阵转换为 ROS Point 数组。
    Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
    bspline.pos_pts.reserve(pos_pts.cols());
    for (int i = 0; i < pos_pts.cols(); ++i)
    {
      geometry_msgs::msg::Point pt;
      pt.x = pos_pts(0, i);
      pt.y = pos_pts(1, i);
      pt.z = pos_pts(2, i);
      bspline.pos_pts.push_back(pt);
    }

    // 填充 B-spline knot 向量。
    Eigen::VectorXd knots = info->position_traj_.getKnot();

    bspline.knots.reserve(knots.rows());
    for (int i = 0; i < knots.rows(); ++i)
    {
      bspline.knots.push_back(knots(i));
    }

    // 启动阶段发布：将本机轨迹写入串行启动缓冲并发给下一机。
    if (startup_pub)
    {
      multi_bspline_msgs_buf_.drone_id_from = planner_manager_->pp_.drone_id; // zx-todo
      if ((int)multi_bspline_msgs_buf_.traj.size() == planner_manager_->pp_.drone_id + 1)
      {
        multi_bspline_msgs_buf_.traj.back() = bspline;
      }
      else if ((int)multi_bspline_msgs_buf_.traj.size() == planner_manager_->pp_.drone_id)
      {
        multi_bspline_msgs_buf_.traj.push_back(bspline);
      }
      else
      {
        RCLCPP_ERROR(node_->get_logger(), "Wrong traj nums and drone_id pair!!! traj.size()=%d, drone_id=%d", (int)multi_bspline_msgs_buf_.traj.size(), planner_manager_->pp_.drone_id);
        // return plan_and_refine_success;
      }
      // swarm_trajs_pub_.publish(multi_bspline_msgs_buf_);
      swarm_trajs_pub_->publish(multi_bspline_msgs_buf_);
    }

    // 常规广播：始终对外发布本机轨迹，供其他无人机进行避碰与重规划参考。
    broadcast_bspline_pub_->publish(bspline);
  }

  bool EGOReplanFSM::callEmergencyStop(Eigen::Vector3d stop_pos)
  {

    planner_manager_->EmergencyStop(stop_pos);

    auto info = &planner_manager_->local_data_;

    /* publish traj */
    traj_utils::msg::Bspline bspline;
    bspline.order = 3;
    bspline.start_time = info->start_time_;
    bspline.traj_id = info->traj_id_;

    Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
    bspline.pos_pts.reserve(pos_pts.cols());
    for (int i = 0; i < pos_pts.cols(); ++i)
    {
      geometry_msgs::msg::Point pt;
      pt.x = pos_pts(0, i);
      pt.y = pos_pts(1, i);
      pt.z = pos_pts(2, i);
      bspline.pos_pts.push_back(pt);
    }

    Eigen::VectorXd knots = info->position_traj_.getKnot();
    bspline.knots.reserve(knots.rows());
    for (int i = 0; i < knots.rows(); ++i)
    {
      bspline.knots.push_back(knots(i));
    }

    bspline_pub_->publish(bspline);

    return true;
  }

  void EGOReplanFSM::getLocalTarget()
  {
    double t;

    double t_step = planning_horizen_ / 20 / planner_manager_->pp_.max_vel_;
    double dist_min = 9999, dist_min_t = 0.0;
    for (t = planner_manager_->global_data_.last_progress_time_; t < planner_manager_->global_data_.global_duration_; t += t_step)
    {
      Eigen::Vector3d pos_t = planner_manager_->global_data_.getPosition(t);
      double dist = (pos_t - start_pt_).norm();

      if (t < planner_manager_->global_data_.last_progress_time_ + 1e-5 && dist > planning_horizen_)
      {
        // Important cornor case!
        for (; t < planner_manager_->global_data_.global_duration_; t += t_step)
        {
          Eigen::Vector3d pos_t_temp = planner_manager_->global_data_.getPosition(t);
          double dist_temp = (pos_t_temp - start_pt_).norm();
          if (dist_temp < planning_horizen_)
          {
            pos_t = pos_t_temp;
            dist = (pos_t - start_pt_).norm();
            cout << "Escape cornor case \"getLocalTarget\"" << endl;
            break;
          }
        }
      }

      if (dist < dist_min)
      {
        dist_min = dist;
        dist_min_t = t;
      }

      if (dist >= planning_horizen_)
      {
        local_target_pt_ = pos_t;
        planner_manager_->global_data_.last_progress_time_ = dist_min_t;
        break;
      }
    }
    if (t > planner_manager_->global_data_.global_duration_) // Last global point
    {
      local_target_pt_ = end_pt_;
      planner_manager_->global_data_.last_progress_time_ = planner_manager_->global_data_.global_duration_;
    }

    if ((end_pt_ - local_target_pt_).norm() < (planner_manager_->pp_.max_vel_ * planner_manager_->pp_.max_vel_) / (2 * planner_manager_->pp_.max_acc_))
    {
      local_target_vel_ = Eigen::Vector3d::Zero();
    }
    else
    {
      local_target_vel_ = planner_manager_->global_data_.getVelocity(t);
    }
  }

  void EGOReplanFSM::publishControlMode(uint8_t mode)
  {
    auto msg = std_msgs::msg::UInt8();
    msg.data = mode;
    control_mode_pub_->publish(msg);
    RCLCPP_DEBUG(node_->get_logger(), "Published control mode: %d", mode);
  }

  void EGOReplanFSM::publishPIDTarget(double x, double y, double z, double yaw)
  {
    std_msgs::msg::Float32MultiArray msg;
    msg.data.resize(4);
    msg.data[0] = static_cast<float>(x * 100.0); // m -> cm
    msg.data[1] = static_cast<float>(y * 100.0);
    msg.data[2] = static_cast<float>(z * 100.0);
    msg.data[3] = static_cast<float>(yaw);
    target_position_pub_->publish(msg);
  }

  void EGOReplanFSM::publishHoverTargetFromLastWaypoint()
  {
    if (!have_hover_target_)
    {
      return;
    }
    publishPIDTarget(end_pt_(0), end_pt_(1), end_pt_(2), 0.0);
  }

  void EGOReplanFSM::dualVerifiedCallback(const std::shared_ptr<const std_msgs::msg::Int8> &msg)
  {
    dual_verified_ = msg->data;
  }

  void EGOReplanFSM::heightCallback(const std::shared_ptr<const std_msgs::msg::Int16> &msg)
  {
    current_height_cm_ = msg->data;
  }

  Eigen::Vector3d EGOReplanFSM::calculateXyHoldVelocityBody(const Eigen::Vector2d &hold_xy) const
  {
    Eigen::Vector2d vel_world =
      descend_xy_kp_ * (hold_xy - odom_pos_.head<2>()) -
      descend_xy_kd_ * odom_vel_.head<2>();
    if (vel_world.norm() > descend_xy_max_speed_)
      vel_world = vel_world.normalized() * descend_xy_max_speed_;

    const double yaw_rad = current_yaw_deg_ * M_PI / 180.0;
    return Eigen::Vector3d(
      vel_world.x() * std::cos(yaw_rad) + vel_world.y() * std::sin(yaw_rad),
      -vel_world.x() * std::sin(yaw_rad) + vel_world.y() * std::cos(yaw_rad),
      0.0);
  }

  void EGOReplanFSM::publishVisionPositionCmd(const Eigen::Vector3d &vel_body, double vel_z_world)
  {
    quadrotor_msgs::msg::PositionCommand cmd;
    cmd.header.stamp = node_->now();
    cmd.header.frame_id = "world";
    cmd.position.x = odom_pos_(0);
    cmd.position.y = odom_pos_(1);
    cmd.position.z = odom_pos_(2);

    // Body-frame velocity (uart_to_stm32 skips world→body transform in VISION_GUIDED mode)
    cmd.velocity.x = vel_body.x();
    cmd.velocity.y = vel_body.y();
    cmd.velocity.z = vel_z_world;

    cmd.acceleration.x = 0.0;
    cmd.acceleration.y = 0.0;
    cmd.acceleration.z = 0.0;
    cmd.yaw = 0.0;
    cmd.yaw_dot = 0.0;
    cmd.trajectory_flag = quadrotor_msgs::msg::PositionCommand::TRAJECTORY_STATUS_READY;

    vision_pos_cmd_pub_->publish(cmd);
  }


} // namespace ego_planner
