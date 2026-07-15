#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <queue>
#include <string>
#include <unordered_map>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <drone_task_interfaces/msg/goal_with_type.hpp>
#include <drone_task_interfaces/msg/global_path_with_goal.hpp>
#include <pcl/PCLPointCloud2.h>
#include <pcl/conversions.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

class GlobalPcdPlanner : public rclcpp::Node
{
public:
  // 初始化全局规划器参数、订阅与发布器。
  GlobalPcdPlanner()
  : Node("global_pcd_planner_node")
  {
    declare_parameter<std::string>("pcd_path", "/home/intelcup/ws_drone_total/maps/site_001/global_map_ds.pcd");
    declare_parameter<std::string>("world_frame", "world");
    declare_parameter<double>("resolution", 0.25);
    declare_parameter<double>("inflation_radius", 0.35);
    declare_parameter<double>("planning_z", 1.0);
    declare_parameter<double>("obstacle_min_z", -1.0);
    declare_parameter<double>("obstacle_max_z", 3.0);
    declare_parameter<double>("map_margin", 2.0);
    declare_parameter<double>("path_min_spacing", 0.5);
    declare_parameter<bool>("enable_ray_clearing", true);
    declare_parameter<double>("clearing_ttl", 2.0);
    declare_parameter<double>("ray_step", 0.15);
    declare_parameter<double>("hit_keep_radius", 0.45);
    declare_parameter<double>("effective_grid_publish_period", 1.0);
    declare_parameter<bool>("enable_corrected_global_pcd", true);
    declare_parameter<double>("voxel_resolution_z", 0.25);
    declare_parameter<double>("corrected_map_publish_period", 1.0);
    declare_parameter<std::string>("goal_topic", "/goal_with_type");

    pcd_path_ = get_parameter("pcd_path").as_string();
    world_frame_ = get_parameter("world_frame").as_string();
    resolution_ = get_parameter("resolution").as_double();
    inflation_radius_ = get_parameter("inflation_radius").as_double();
    planning_z_ = get_parameter("planning_z").as_double();
    obstacle_min_z_ = get_parameter("obstacle_min_z").as_double();
    obstacle_max_z_ = get_parameter("obstacle_max_z").as_double();
    map_margin_ = get_parameter("map_margin").as_double();
    path_min_spacing_ = get_parameter("path_min_spacing").as_double();
    enable_ray_clearing_ = get_parameter("enable_ray_clearing").as_bool();
    clearing_ttl_ = get_parameter("clearing_ttl").as_double();
    ray_step_ = get_parameter("ray_step").as_double();
    hit_keep_radius_ = get_parameter("hit_keep_radius").as_double();
    effective_grid_publish_period_ = get_parameter("effective_grid_publish_period").as_double();
    enable_corrected_global_pcd_ = get_parameter("enable_corrected_global_pcd").as_bool();
    voxel_resolution_z_ = get_parameter("voxel_resolution_z").as_double();
    corrected_map_publish_period_ = get_parameter("corrected_map_publish_period").as_double();
    goal_topic_ = get_parameter("goal_topic").as_string();
    if (voxel_resolution_z_ <= 0.0) {
      voxel_resolution_z_ = resolution_;
    }

    map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "pcd_map", rclcpp::QoS(1).reliable().transient_local());
    effective_grid_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "effective_grid_cloud", rclcpp::QoS(1).reliable().transient_local());
    corrected_global_pcd_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "corrected_global_pcd", rclcpp::QoS(1).reliable().transient_local());

    map_ready_ = loadPcdMap();
    if (map_ready_) {
      publishPcdMap();
    }

    const auto odom_qos = rclcpp::QoS(10).best_effort();
    const auto goal_qos = rclcpp::QoS(10).reliable();
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "odom", odom_qos,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        latest_odom_ = msg;
      });
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "cloud", rclcpp::QoS(2).best_effort(),
      [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        handleCloud(*msg);
    });
    goal_sub_ = create_subscription<drone_task_interfaces::msg::GoalWithType>(
      goal_topic_, goal_qos,
      [this](const drone_task_interfaces::msg::GoalWithType::SharedPtr msg) {
        RCLCPP_INFO(get_logger(), "Received goal: (%.2f, %.2f, %.2f) type=%d dwell=%.1fs yaw=%.1f interrupt_mode=%d",
                    msg->goal.pose.position.x, msg->goal.pose.position.y, msg->goal.pose.position.z,
                    msg->goal_type, msg->dwell_time, msg->yaw_deg, msg->interrupt_mode);
        planToGoal(*msg);
      });
    global_path_pub_ = create_publisher<drone_task_interfaces::msg::GlobalPathWithGoal>(
      "global_path", rclcpp::QoS(1).reliable());

    const auto publish_period = std::chrono::duration<double>(
      std::max(0.1, effective_grid_publish_period_));

    effective_grid_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(publish_period),
      [this]() {
        if (map_ready_) {
          publishEffectiveGrid();
        }
      });

    const auto corrected_publish_period = std::chrono::duration<double>(
      std::max(0.1, corrected_map_publish_period_));
      
    corrected_global_pcd_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(corrected_publish_period),
      [this]() {
        if (map_ready_ && enable_corrected_global_pcd_) {
          publishCorrectedGlobalPcd();
        }
      });
  }

private:
  struct NodeRecord
  {
    double g{std::numeric_limits<double>::infinity()};
    int parent{-1};
    bool closed{false};
  };

  struct QueueItem
  {
    int index;
    double f;
    bool operator<(const QueueItem &other) const
    {
      return f > other.f;
    }
  };

  // 加载PCD文件，构建膨胀后的2D占据栅格并缓存边界。
  bool loadPcdMap()
  {
    if (pcd_path_.empty()) {
      RCLCPP_ERROR(get_logger(), "pcd_path is empty; global PCD planner disabled.");
      return false;
    }

    pcl::PCLPointCloud2 blob;
    if (pcl::io::loadPCDFile(pcd_path_, blob) != 0) {
      RCLCPP_ERROR(get_logger(), "Failed to load PCD map: %s", pcd_path_.c_str());
      return false;
    }

    pcl_conversions::fromPCL(blob, pcd_map_msg_);
    pcd_map_msg_.header.frame_id = world_frame_;

    pcl::PointCloud<pcl::PointXYZ> cloud;
    pcl::fromPCLPointCloud2(blob, cloud);
    if (cloud.empty()) {
      RCLCPP_ERROR(get_logger(), "PCD map has no XYZ points: %s", pcd_path_.c_str());
      return false;
    }

    min_x_ = min_y_ = std::numeric_limits<double>::infinity();
    min_z_ = std::numeric_limits<double>::infinity();
    max_x_ = max_y_ = -std::numeric_limits<double>::infinity();
    max_z_ = -std::numeric_limits<double>::infinity();
    std::vector<Eigen::Vector2d> obstacle_points;
    obstacle_points.reserve(cloud.size());
    global_cloud_.clear();
    global_cloud_.header.frame_id = world_frame_;
    global_cloud_.reserve(cloud.size());

    for (const auto &pt : cloud.points) {
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
        continue;
      }
      min_x_ = std::min(min_x_, static_cast<double>(pt.x));
      min_y_ = std::min(min_y_, static_cast<double>(pt.y));
      min_z_ = std::min(min_z_, static_cast<double>(pt.z));
      max_x_ = std::max(max_x_, static_cast<double>(pt.x));
      max_y_ = std::max(max_y_, static_cast<double>(pt.y));
      max_z_ = std::max(max_z_, static_cast<double>(pt.z));
      global_cloud_.push_back(pt);
      if (pt.z >= obstacle_min_z_ && pt.z <= obstacle_max_z_) {
        obstacle_points.emplace_back(pt.x, pt.y);
      }
    }

    if (!std::isfinite(min_x_) || obstacle_points.empty()) {
      RCLCPP_ERROR(get_logger(), "PCD map has no usable obstacle points.");
      return false;
    }

    min_x_ -= map_margin_;
    min_y_ -= map_margin_;
    min_z_ -= map_margin_;
    max_x_ += map_margin_;
    max_y_ += map_margin_;
    max_z_ += map_margin_;
    width_ = static_cast<int>(std::ceil((max_x_ - min_x_) / resolution_)) + 1;
    height_ = static_cast<int>(std::ceil((max_y_ - min_y_) / resolution_)) + 1;
    depth_ = static_cast<int>(std::ceil((max_z_ - min_z_) / voxel_resolution_z_)) + 1;
    static_occupancy_.assign(width_ * height_, 0);
    cleared_until_.assign(width_ * height_, 0.0);
    cleared_voxels_until_.clear();

    const int inflate_cells = static_cast<int>(std::ceil(inflation_radius_ / resolution_));
    for (const auto &pt : obstacle_points) {
      int cx, cy;
      if (!worldToGrid(pt.x(), pt.y(), cx, cy)) {
        continue;
      }
      for (int dx = -inflate_cells; dx <= inflate_cells; ++dx) {
        for (int dy = -inflate_cells; dy <= inflate_cells; ++dy) {
          if (std::hypot(dx, dy) * resolution_ > inflation_radius_) {
            continue;
          }
          const int nx = cx + dx;
          const int ny = cy + dy;
          if (inBounds(nx, ny)) {
            static_occupancy_[toIndex(nx, ny)] = 1;
          }
        }
      }
    }

    RCLCPP_INFO(
      get_logger(),
      "Loaded global PCD map: %s, grid=%dx%dx%d, resolution=%.2f, voxel_z=%.2f",
      pcd_path_.c_str(), width_, height_, depth_, resolution_, voxel_resolution_z_);
    return true;
  }

  // 发布静态PCD地图与初始有效占据栅格。
  void publishPcdMap()
  {
    pcd_map_msg_.header.stamp = now();
    map_pub_->publish(pcd_map_msg_);
    publishEffectiveGrid();
    if (enable_corrected_global_pcd_) {
      publishCorrectedGlobalPcd();
    }
    RCLCPP_INFO(
      get_logger(), "Published global PCD map on pcd_map with %u points.",
      pcd_map_msg_.width * pcd_map_msg_.height);
  }

  // 使用点云命中结果进行射线清障。
  void handleCloud(const sensor_msgs::msg::PointCloud2 &msg)
  {
    if (!enable_ray_clearing_ || !map_ready_ || !latest_odom_) {
      return;
    }

    pcl::PointCloud<pcl::PointXYZ> cloud;
    pcl::fromROSMsg(msg, cloud);
    if (cloud.empty()) {
      return;
    }

    const Eigen::Vector2d origin_2d(
      latest_odom_->pose.pose.position.x,
      latest_odom_->pose.pose.position.y);
    const Eigen::Vector3d origin_3d(
      latest_odom_->pose.pose.position.x,
      latest_odom_->pose.pose.position.y,
      latest_odom_->pose.pose.position.z);
    const double clear_until = now().seconds() + std::max(0.1, clearing_ttl_);
    std::size_t cleared_cells = 0;
    std::size_t cleared_voxels = 0;

    for (const auto &pt : cloud.points) {
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
        continue;
      }
      if (pt.z < obstacle_min_z_ || pt.z > obstacle_max_z_) {
        continue;
      }
      const double step = std::max(0.05, ray_step_);

      const Eigen::Vector2d hit_2d(pt.x, pt.y);
      const Eigen::Vector2d ray_2d = hit_2d - origin_2d;
      const double ray_length_2d = ray_2d.norm();
      const double clear_length_2d = ray_length_2d - std::max(0.0, hit_keep_radius_);
      if (clear_length_2d > resolution_) {
        const Eigen::Vector2d direction_2d = ray_2d / ray_length_2d;
        for (double d = 0.0; d <= clear_length_2d; d += step) {
          const Eigen::Vector2d sample = origin_2d + direction_2d * d;
          int gx, gy;
          if (!worldToGrid(sample.x(), sample.y(), gx, gy)) {
            continue;
          }
          const int index = toIndex(gx, gy);
          if (static_occupancy_[index] != 0 && cleared_until_[index] < clear_until) {
            ++cleared_cells;
          }
          cleared_until_[index] = clear_until;
        }
      }

      if (enable_corrected_global_pcd_) {
        const Eigen::Vector3d hit_3d(pt.x, pt.y, pt.z);
        const Eigen::Vector3d ray_3d = hit_3d - origin_3d;
        const double ray_length_3d = ray_3d.norm();
        const double clear_length_3d = ray_length_3d - std::max(0.0, hit_keep_radius_);
        if (clear_length_3d <= std::min(resolution_, voxel_resolution_z_)) {
          continue;
        }
        const Eigen::Vector3d direction_3d = ray_3d / ray_length_3d;
        for (double d = 0.0; d <= clear_length_3d; d += step) {
          const Eigen::Vector3d sample = origin_3d + direction_3d * d;
          int vx, vy, vz;
          if (!worldToVoxel(sample.x(), sample.y(), sample.z(), vx, vy, vz)) {
            continue;
          }
          const auto key = voxelKey(vx, vy, vz);
          const auto it = cleared_voxels_until_.find(key);
          if (it == cleared_voxels_until_.end() || it->second < clear_until) {
            ++cleared_voxels;
          }
          cleared_voxels_until_[key] = clear_until;
        }
      }
    }

    if (cleared_cells > 0) {
      RCLCPP_DEBUG(get_logger(), "Ray-cleared %zu static grid cells.", cleared_cells);
    }
    if (cleared_voxels > 0) {
      RCLCPP_DEBUG(get_logger(), "Ray-cleared %zu global PCD voxels.", cleared_voxels);
    }
  }

  // 发布射线清障后当前仍占据的栅格点云。
  void publishEffectiveGrid()
  {
    pcl::PointCloud<pcl::PointXYZ> cloud;
    cloud.header.frame_id = world_frame_;
    cloud.reserve(static_occupancy_.size());

    const double t = now().seconds();
    for (int y = 0; y < height_; ++y) {
      for (int x = 0; x < width_; ++x) {
        if (!isStaticOccupied(x, y) || isCleared(x, y, t)) {
          continue;
        }
        const auto pt = gridToWorld(x, y);
        cloud.emplace_back(
          static_cast<float>(pt.x()),
          static_cast<float>(pt.y()),
          static_cast<float>(planning_z_));
      }
    }

    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(cloud, msg);
    msg.header.stamp = now();
    msg.header.frame_id = world_frame_;
    effective_grid_pub_->publish(msg);
  }

  // 发布保留三维形态的全局PCD，实时点云射线穿过的体素会被临时清除。
  void publishCorrectedGlobalPcd()
  {
    pcl::PointCloud<pcl::PointXYZ> cloud;
    cloud.header.frame_id = world_frame_;
    cloud.reserve(global_cloud_.size());

    const double t = now().seconds();
    for (const auto &pt : global_cloud_.points) {
      int vx, vy, vz;
      if (!worldToVoxel(pt.x, pt.y, pt.z, vx, vy, vz)) {
        continue;
      }
      if (isVoxelCleared(vx, vy, vz, t)) {
        continue;
      }
      cloud.push_back(pt);
    }

    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(cloud, msg);
    msg.header.stamp = now();
    msg.header.frame_id = world_frame_;
    corrected_global_pcd_pub_->publish(msg);
  }

  // 规划并发布到目标点的全局路径。
  void planToGoal(const drone_task_interfaces::msg::GoalWithType &goal_with_type)
  {
    if (!map_ready_) {
      RCLCPP_ERROR(get_logger(), "Global map is not ready.");
      return;
    }

    const auto &goal_pose = goal_with_type.goal.pose;

    double start_x, start_y;
    if (goal_with_type.interrupt_mode == 0 && last_goal_position_.has_value())
    {
      // QUEUE 模式: 从上一次目标位置起算，保证路径链连续性
      start_x = last_goal_position_->x;
      start_y = last_goal_position_->y;
      if (!latest_odom_) {
        RCLCPP_WARN(get_logger(), "Ignore goal before world odometry is ready.");
        return;
      }
    }
    else
    {
      // INTERRUPT 模式或首次目标: 从无人机当前位置起算
      if (!latest_odom_) {
        RCLCPP_WARN(get_logger(), "Ignore goal before world odometry is ready.");
        return;
      }
      start_x = latest_odom_->pose.pose.position.x;
      start_y = latest_odom_->pose.pose.position.y;
    }

    int sx, sy, gx, gy;
    if (!worldToGrid(start_x, start_y, sx, sy) ||
        !worldToGrid(goal_pose.position.x, goal_pose.position.y, gx, gy))
    {
      RCLCPP_ERROR(get_logger(), "Start or goal is outside global PCD map bounds.");
      return;
    }

    if (!adjustToFree(sx, sy) || !adjustToFree(gx, gy)) {
      RCLCPP_ERROR(get_logger(), "Unable to find free start or goal cell.");
      return;
    }

    std::vector<int> path_indices;
    if (!runAStar(sx, sy, gx, gy, path_indices)) {
      RCLCPP_ERROR(get_logger(), "Global A* failed.");
      return;
    }

    latest_goal_type_ = goal_with_type.goal_type;
    latest_dwell_time_ = goal_with_type.dwell_time;
    latest_yaw_deg_ = goal_with_type.yaw_deg;
    latest_interrupt_mode_ = goal_with_type.interrupt_mode;

    // 记录本次目标位置，供下次 QUEUE 模式使用
    last_goal_position_ = goal_pose.position;

    publishPath(path_indices);
  }

  // 在占据栅格上运行A*并返回路径索引序列。
  bool runAStar(const int sx, const int sy, const int gx, const int gy, std::vector<int> &path)
  {
    const int start_idx = toIndex(sx, sy);
    const int goal_idx = toIndex(gx, gy);
    std::vector<NodeRecord> records(width_ * height_);
    std::priority_queue<QueueItem> open;

    records[start_idx].g = 0.0;
    open.push({start_idx, heuristic(sx, sy, gx, gy)});

    const int dxs[8] = {1, 1, 0, -1, -1, -1, 0, 1};
    const int dys[8] = {0, 1, 1, 1, 0, -1, -1, -1};

    while (!open.empty()) {
      const int current = open.top().index;
      open.pop();
      if (records[current].closed) {
        continue;
      }
      records[current].closed = true;
      if (current == goal_idx) {
        reconstructPath(records, goal_idx, path);
        return true;
      }

      int cx, cy;
      indexToGrid(current, cx, cy);
      for (int i = 0; i < 8; ++i) {
        const int nx = cx + dxs[i];
        const int ny = cy + dys[i];
        if (!inBounds(nx, ny) || isOccupied(nx, ny)) {
          continue;
        }
        const int next = toIndex(nx, ny);
        const double step = (dxs[i] == 0 || dys[i] == 0) ? 1.0 : std::sqrt(2.0);
        const double tentative_g = records[current].g + step;
        if (tentative_g < records[next].g) {
          records[next].g = tentative_g;
          records[next].parent = current;
          open.push({next, tentative_g + heuristic(nx, ny, gx, gy)});
        }
      }
    }
    return false;
  }

  // 回溯父节点构建从起点到终点的路径。
  void reconstructPath(const std::vector<NodeRecord> &records, int current, std::vector<int> &path) const
  {
    path.clear();
    while (current >= 0) {
      path.push_back(current);
      current = records[current].parent;
    }
    std::reverse(path.begin(), path.end());
  }

  // 将栅格索引转换为带最小间距的ROS路径，并发布合并后的路径与目标信息。
  void publishPath(const std::vector<int> &path_indices)
  {
    drone_task_interfaces::msg::GlobalPathWithGoal msg;
    msg.header.stamp = now();
    msg.header.frame_id = world_frame_;
    msg.goal_type = latest_goal_type_;
    msg.dwell_time = latest_dwell_time_;
    msg.yaw_deg = latest_yaw_deg_;
    msg.interrupt_mode = latest_interrupt_mode_;

    auto &path = msg.path;
    path.header = msg.header;
    const double z = planning_z_;

    Eigen::Vector2d last_pt(
      std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::quiet_NaN());
    for (const int index : path_indices) {
      int gx, gy;
      indexToGrid(index, gx, gy);
      const Eigen::Vector2d pt = gridToWorld(gx, gy);
      if (std::isfinite(last_pt.x()) && (pt - last_pt).norm() < path_min_spacing_) {
        continue;
      }
      geometry_msgs::msg::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position.x = pt.x();
      pose.pose.position.y = pt.y();
      pose.pose.position.z = z;
      pose.pose.orientation.w = 1.0;
      path.poses.push_back(pose);
      last_pt = pt;
    }

    if (path.poses.empty() && !path_indices.empty()) {
      int gx, gy;
      indexToGrid(path_indices.back(), gx, gy);
      const auto pt = gridToWorld(gx, gy);
      geometry_msgs::msg::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position.x = pt.x();
      pose.pose.position.y = pt.y();
      pose.pose.position.z = z;
      pose.pose.orientation.w = 1.0;
      path.poses.push_back(pose);
    }

    global_path_pub_->publish(msg);

    RCLCPP_INFO(get_logger(), "Published global path with %zu waypoints, type=%d.",
                msg.path.poses.size(), msg.goal_type);
  }

  // 在小半径内将栅格点调整到最近的空闲单元。
  bool adjustToFree(int &x, int &y) const
  {
    if (!isOccupied(x, y)) {
      return true;
    }
    const int max_radius = static_cast<int>(std::ceil(2.0 / resolution_));
    for (int r = 1; r <= max_radius; ++r) {
      for (int dx = -r; dx <= r; ++dx) {
        for (int dy = -r; dy <= r; ++dy) {
          if (std::abs(dx) != r && std::abs(dy) != r) {
            continue;
          }
          const int nx = x + dx;
          const int ny = y + dy;
          if (inBounds(nx, ny) && !isOccupied(nx, ny)) {
            x = nx;
            y = ny;
            return true;
          }
        }
      }
    }
    return false;
  }

  // 将世界坐标转换为栅格索引。
  bool worldToGrid(const double x, const double y, int &gx, int &gy) const
  {
    gx = static_cast<int>(std::floor((x - min_x_) / resolution_));
    gy = static_cast<int>(std::floor((y - min_y_) / resolution_));
    return inBounds(gx, gy);
  }

  // 将栅格索引转换为单元中心的世界坐标。
  Eigen::Vector2d gridToWorld(const int gx, const int gy) const
  {
    return Eigen::Vector2d(
      min_x_ + (static_cast<double>(gx) + 0.5) * resolution_,
      min_y_ + (static_cast<double>(gy) + 0.5) * resolution_);
  }

  // 判断栅格索引是否在地图范围内。
  bool inBounds(const int x, const int y) const
  {
    return x >= 0 && y >= 0 && x < width_ && y < height_;
  }

  // 将二维栅格坐标转换为线性索引。
  int toIndex(const int x, const int y) const
  {
    return y * width_ + x;
  }

  // 将线性索引转换为二维栅格坐标。
  void indexToGrid(const int index, int &x, int &y) const
  {
    x = index % width_;
    y = index / width_;
  }

  // 将世界坐标转换为三维体素索引。
  bool worldToVoxel(const double x, const double y, const double z, int &vx, int &vy, int &vz) const
  {
    vx = static_cast<int>(std::floor((x - min_x_) / resolution_));
    vy = static_cast<int>(std::floor((y - min_y_) / resolution_));
    vz = static_cast<int>(std::floor((z - min_z_) / voxel_resolution_z_));
    return inBounds3d(vx, vy, vz);
  }

  // 判断三维体素索引是否在全局PCD边界内。
  bool inBounds3d(const int x, const int y, const int z) const
  {
    return inBounds(x, y) && z >= 0 && z < depth_;
  }

  // 将三维体素坐标转换为线性键。
  std::int64_t voxelKey(const int x, const int y, const int z) const
  {
    return (static_cast<std::int64_t>(z) * height_ + y) * width_ + x;
  }

  // 判断栅格在射线清障后是否仍占据。
  bool isOccupied(const int x, const int y) const
  {
    return isStaticOccupied(x, y) && !isCleared(x, y, now().seconds());
  }

  // 判断栅格是否被标记为静态障碍。
  bool isStaticOccupied(const int x, const int y) const
  {
    return static_occupancy_[toIndex(x, y)] != 0;
  }

  // 判断栅格在给定时间是否被临时清除。
  bool isCleared(const int x, const int y, const double time_s) const
  {
    return cleared_until_[toIndex(x, y)] > time_s;
  }

  // 判断三维体素在给定时间是否被临时清除。
  bool isVoxelCleared(const int x, const int y, const int z, const double time_s) const
  {
    const auto it = cleared_voxels_until_.find(voxelKey(x, y, z));
    return it != cleared_voxels_until_.end() && it->second > time_s;
  }

  // A*搜索的欧氏距离启发函数。
  double heuristic(const int x, const int y, const int gx, const int gy) const
  {
    return std::hypot(x - gx, y - gy);
  }

  std::string pcd_path_;
  std::string world_frame_;
  double resolution_{0.25};
  double inflation_radius_{0.35};
  double planning_z_{1.0};
  double obstacle_min_z_{-1.0};
  double obstacle_max_z_{3.0};
  double map_margin_{2.0};
  double path_min_spacing_{0.5};
  bool enable_ray_clearing_{true};
  double clearing_ttl_{2.0};
  double ray_step_{0.15};
  double hit_keep_radius_{0.45};
  double effective_grid_publish_period_{1.0};
  bool enable_corrected_global_pcd_{true};
  double voxel_resolution_z_{0.25};
  double corrected_map_publish_period_{1.0};
  std::string goal_topic_;
  bool map_ready_{false};
  double min_x_{0.0};
  double min_y_{0.0};
  double min_z_{0.0};
  double max_x_{0.0};
  double max_y_{0.0};
  double max_z_{0.0};
  int width_{0};
  int height_{0};
  int depth_{0};
  std::vector<uint8_t> static_occupancy_;
  std::vector<double> cleared_until_;
  std::unordered_map<std::int64_t, double> cleared_voxels_until_;
  pcl::PointCloud<pcl::PointXYZ> global_cloud_;

  nav_msgs::msg::Odometry::SharedPtr latest_odom_;
  std::optional<geometry_msgs::msg::Point> last_goal_position_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<drone_task_interfaces::msg::GoalWithType>::SharedPtr goal_sub_;
  rclcpp::Publisher<drone_task_interfaces::msg::GlobalPathWithGoal>::SharedPtr global_path_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr effective_grid_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr corrected_global_pcd_pub_;
  rclcpp::TimerBase::SharedPtr effective_grid_timer_;
  rclcpp::TimerBase::SharedPtr corrected_global_pcd_timer_;
  uint8_t latest_goal_type_{0};
  double latest_dwell_time_{0.0};
  double latest_yaw_deg_{-1.0};
  uint8_t latest_interrupt_mode_{0};
  sensor_msgs::msg::PointCloud2 pcd_map_msg_;
};

// 启动全局PCD规划器的ROS 2节点。
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GlobalPcdPlanner>());
  rclcpp::shutdown();
  return 0;
}
