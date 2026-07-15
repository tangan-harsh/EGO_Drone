#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Dense>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/icp.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>

#include "lidarIrisDescriptor.h"

namespace
{
using PointT = pcl::PointXYZI;

struct KeyframeRecord
{
  // 离线地图包中一帧关键帧的全局信息。index 是贯穿 CSV、描述子和子地图 PCD 的主键。
  int index = 0;
  double timestamp = 0.0;
  int robot_id = 0;
  std::string robot_name;
  std::string frame_id;
  // 关键帧在全局地图坐标系下的位姿，后续作为 ICP 初值的平移和姿态来源。
  Eigen::Vector3f translation = Eigen::Vector3f::Zero();
  Eigen::Quaternionf rotation = Eigen::Quaternionf::Identity();
  // 地图包内保存的原始关键帧点云路径和对应的 Lidar-Iris 描述子路径。
  std::string keyframe_pcd;
  std::string descriptor_file;
};

// 拆分地图包 CSV 行，地图导出字段本身不包含逗号转义。
std::vector<std::string> splitCsvLine(const std::string &line)
{
  std::vector<std::string> result;
  std::stringstream ss(line);
  std::string item;
  while (std::getline(ss, item, ','))
  {
    result.push_back(item);
  }
  return result;
}

// 拼接地图包内相对路径；绝对路径保持原样。
std::string joinPath(const std::string &base, const std::string &relative)
{
  if (base.empty() || relative.empty() || relative[0] == '/')
  {
    return relative.empty() ? base : relative;
  }
  return base.back() == '/' ? base + relative : base + "/" + relative;
}

// 将相对路径解释为工作空间内路径，便于 launch/config 使用 maps/site_xxx。
std::string resolveWorkspacePath(const std::string &path)
{
  if (path.empty() || path[0] == '/')
  {
    return path;
  }
  return joinPath(WORKSPACE_DIR, path);
}

// 地图包子地图文件名使用 6 位补零的关键帧编号。
std::string formatIndex(const int index)
{
  std::ostringstream oss;
  oss << std::setw(6) << std::setfill('0') << index;
  return oss.str();
}

// 用地图关键帧位姿叠加 Lidar-Iris 估计的 yaw 偏移，生成 ICP 初值。
Eigen::Matrix4f poseWithYawBiasToMatrix(const KeyframeRecord &record, const float yaw_bias)
{
  const Eigen::Vector3f rpy = record.rotation.normalized().toRotationMatrix().eulerAngles(0, 1, 2);
  Eigen::AngleAxisf roll(rpy.x(), Eigen::Vector3f::UnitX());
  Eigen::AngleAxisf pitch(rpy.y(), Eigen::Vector3f::UnitY());
  Eigen::AngleAxisf yaw(rpy.z() + yaw_bias, Eigen::Vector3f::UnitZ());

  Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
  transform.block<3, 3>(0, 0) = (yaw * pitch * roll).toRotationMatrix();
  transform.block<3, 1>(0, 3) = record.translation;
  return transform;
}

// 读取地图包中的优化关键帧索引和全局位姿。
bool loadKeyframes(const std::string &csv_path, std::vector<KeyframeRecord> &records)
{
  std::ifstream in(csv_path);
  if (!in.is_open())
  {
    return false;
  }

  std::string line;
  std::getline(in, line);
  while (std::getline(in, line))
  {
    if (line.empty())
    {
      continue;
    }

    const auto cols = splitCsvLine(line);
    if (cols.size() != 14)
    {
      continue;
    }

    KeyframeRecord record;
    record.index = std::stoi(cols[0]);
    record.timestamp = std::stod(cols[1]);
    record.robot_id = std::stoi(cols[2]);
    record.robot_name = cols[3];
    record.frame_id = cols[4];
    record.translation.x() = std::stof(cols[5]);
    record.translation.y() = std::stof(cols[6]);
    record.translation.z() = std::stof(cols[7]);
    record.rotation = Eigen::Quaternionf(
      std::stof(cols[11]),
      std::stof(cols[8]),
      std::stof(cols[9]),
      std::stof(cols[10]));
    record.keyframe_pcd = cols[12];
    record.descriptor_file = cols[13];
    records.push_back(record);
  }

  std::sort(records.begin(), records.end(), [](const KeyframeRecord &lhs, const KeyframeRecord &rhs) {
    return lhs.index < rhs.index;
  });
  return !records.empty();
}

// 读取单个 Lidar-Iris 二进制描述子文件。
bool loadDescriptorBinary(const std::string &path, int &keyframe_index, std::vector<float> &values)
{
  std::ifstream in(path, std::ios::in | std::ios::binary);
  if (!in.is_open())
  {
    return false;
  }

  uint32_t version = 0;
  int32_t robot_id = 0;
  int32_t index = 0;
  uint32_t dimension = 0;
  in.read(reinterpret_cast<char *>(&version), sizeof(version));
  in.read(reinterpret_cast<char *>(&robot_id), sizeof(robot_id));
  in.read(reinterpret_cast<char *>(&index), sizeof(index));
  in.read(reinterpret_cast<char *>(&dimension), sizeof(dimension));
  if (!in.good() || version != 1 || dimension == 0)
  {
    return false;
  }

  values.resize(dimension);
  in.read(reinterpret_cast<char *>(values.data()), dimension * sizeof(float));
  if (!in.good())
  {
    return false;
  }

  keyframe_index = index;
  return true;
}
}  // namespace

class RelocalizationNode : public rclcpp::Node
{
public:
  RelocalizationNode()
  : Node("dcl_slam_relocalization_node"),
    descriptor_(nullptr)
  {
    // 参数先声明再读取，便于 launch/config 覆盖默认地图路径、话题和匹配阈值。
    declareParameters();
    readParameters();

    // status 用轻量字符串暴露每次重定位结果；点云话题主要用于 RViz 调试配准效果。
    status_pub_ = create_publisher<std_msgs::msg::String>("relocalization/status", rclcpp::QoS(5).best_effort());
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("relocalization/odometry", rclcpp::QoS(5).best_effort());
    aligned_scan_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "relocalization/current_scan_aligned", rclcpp::QoS(1).best_effort());
    submap_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "relocalization/matched_submap", rclcpp::QoS(1).best_effort());

    if (!loadMapPackage())
    {
      map_loaded_ = false;
      RCLCPP_ERROR(get_logger(), "Relocalization map package load failed: %s", map_directory_.c_str());
    }
    else
    {
      map_loaded_ = true;
      RCLCPP_INFO(
        get_logger(), "Loaded relocalization map: %zu keyframes, %zu descriptors, %zu submaps",
        keyframes_.size(), map_descriptor_count_, submaps_.size());
    }

    const auto qos = rclcpp::QoS(5).best_effort();
    // 回调只缓存最新消息，真正计算由定时器统一触发，避免点云到达频率直接拖住处理链路。
    scan_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      scan_topic_, qos, [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        latest_scan_ = msg;
      });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, qos, [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        latest_odom_ = msg;
      });

    timer_ = create_wall_timer(
      std::chrono::duration<double>(process_interval_s_),
      [this]() {
        process();
      });
  }

private:
  void declareParameters()
  {
    // 输入/输出配置。
    declare_parameter<std::string>("relocalization.map_directory", "maps/site_001");
    declare_parameter<std::string>("relocalization.scan_topic", "drone_0_cloud_registered_body");
    declare_parameter<std::string>("relocalization.odom_topic", "drone_0_Odometry");
    declare_parameter<std::string>("relocalization.world_frame", "world");
    declare_parameter<std::string>("relocalization.odom_frame", "camera_init");
    declare_parameter<std::string>("relocalization.body_frame", "body");
    // 处理频率和点云预处理参数。
    declare_parameter<double>("relocalization.process_interval", 1.0);
    declare_parameter<int>("relocalization.min_scan_points", 300);
    declare_parameter<double>("relocalization.voxel_leaf_size", 0.2);
    // ICP 精配准参数：描述子只给候选位置，最终位姿仍由 ICP 验证。
    declare_parameter<double>("relocalization.icp_max_correspondence_distance", 2.0);
    declare_parameter<int>("relocalization.icp_max_iterations", 80);
    declare_parameter<double>("relocalization.fitness_score_threshold", 0.2);
    // Lidar-Iris 全局检索参数，控制候选数量、相似度阈值和描述子分辨率。
    declare_parameter<double>("relocalization.descriptor_distance_threshold", 0.35);
    declare_parameter<int>("relocalization.knn_candidates", 6);
    declare_parameter<int>("relocalization.match_mode", 2);
    declare_parameter<int>("relocalization.iris_row", 80);
    declare_parameter<int>("relocalization.iris_column", 360);
    declare_parameter<int>("relocalization.n_scan", 4);
  }

  void readParameters()
  {
    // 地图目录允许写相对路径；这里统一展开到工作空间路径，后续文件读取不用再判断。
    map_directory_ = resolveWorkspacePath(get_parameter("relocalization.map_directory").as_string());
    scan_topic_ = get_parameter("relocalization.scan_topic").as_string();
    odom_topic_ = get_parameter("relocalization.odom_topic").as_string();
    world_frame_ = get_parameter("relocalization.world_frame").as_string();
    odom_frame_ = get_parameter("relocalization.odom_frame").as_string();
    body_frame_ = get_parameter("relocalization.body_frame").as_string();
    // 对数值参数做下界保护，防止错误配置导致空点云、零分辨率或 ICP 不迭代。
    process_interval_s_ = std::max(0.1, get_parameter("relocalization.process_interval").as_double());
    min_scan_points_ = std::max(1, static_cast<int>(get_parameter("relocalization.min_scan_points").as_int()));
    voxel_leaf_size_ = std::max(0.01, get_parameter("relocalization.voxel_leaf_size").as_double());
    icp_max_correspondence_distance_ = std::max(
      0.01, get_parameter("relocalization.icp_max_correspondence_distance").as_double());
    icp_max_iterations_ = std::max(1, static_cast<int>(get_parameter("relocalization.icp_max_iterations").as_int()));
    fitness_score_threshold_ = std::max(0.0, get_parameter("relocalization.fitness_score_threshold").as_double());
    descriptor_distance_threshold_ = std::max(
      0.0, get_parameter("relocalization.descriptor_distance_threshold").as_double());
    knn_candidates_ = std::max(1, static_cast<int>(get_parameter("relocalization.knn_candidates").as_int()));
    match_mode_ = static_cast<int>(get_parameter("relocalization.match_mode").as_int());
    iris_row_ = std::max(1, static_cast<int>(get_parameter("relocalization.iris_row").as_int()));
    iris_column_ = std::max(1, static_cast<int>(get_parameter("relocalization.iris_column").as_int()));
    n_scan_ = std::max(1, static_cast<int>(get_parameter("relocalization.n_scan").as_int()));
  }

  // 一次性加载离线地图包：关键帧位姿、Lidar-Iris 描述子和每帧子地图。
  bool loadMapPackage()
  {
    // 同一个 descriptor_ 同时保存离线地图描述子和在线查询描述子，detectInterLoopClosureID 在其中检索闭环候选。
    descriptor_.reset(new lidar_iris_descriptor(
      iris_row_, iris_column_, n_scan_, descriptor_distance_threshold_,
      0, match_mode_, knn_candidates_, 4, 18, 1.6, 0.75, 2, 1));

    if (!loadKeyframes(joinPath(map_directory_, "keyframes_optimized.csv"), keyframes_))
    {
      RCLCPP_ERROR(get_logger(), "Failed to load keyframes_optimized.csv");
      return false;
    }
    for (const auto &record : keyframes_)
    {
      // 建立 index -> 关键帧记录的快速索引，匹配结果返回 index 后可 O(1) 找到全局位姿。
      keyframe_by_index_[record.index] = record;
    }

    const std::string descriptor_index_path = joinPath(map_directory_, "descriptors/index.csv");
    std::ifstream desc_index(descriptor_index_path);
    if (!desc_index.is_open())
    {
      RCLCPP_ERROR(get_logger(), "Failed to open %s", descriptor_index_path.c_str());
      return false;
    }

    std::string line;
    std::getline(desc_index, line);
    while (std::getline(desc_index, line))
    {
      if (line.empty())
      {
        continue;
      }
      const auto cols = splitCsvLine(line);
      if (cols.size() != 7)
      {
        continue;
      }

      const int csv_index = std::stoi(cols[0]);
      const std::string descriptor_path = joinPath(map_directory_, cols[5]);
      int bin_index = -1;
      std::vector<float> values;
      if (!loadDescriptorBinary(descriptor_path, bin_index, values))
      {
        RCLCPP_ERROR(get_logger(), "Failed to load descriptor %s", descriptor_path.c_str());
        return false;
      }
      if (bin_index != csv_index)
      {
        RCLCPP_WARN(
          get_logger(), "Descriptor index mismatch: csv=%d bin=%d path=%s",
          csv_index, bin_index, descriptor_path.c_str());
      }
      // robot_id 固定写 0：这里使用离线地图作为同一检索库，bin_index 保留真实关键帧编号。
      descriptor_->saveDescriptorAndKey(values.data(), 0, bin_index);
      ++map_descriptor_count_;
    }

    for (const auto &record : keyframes_)
    {
      pcl::PointCloud<PointT>::Ptr submap(new pcl::PointCloud<PointT>());
      // 子地图文件名按关键帧 index 命名，和 keyframes_optimized.csv 中的 index 对齐。
      const std::string submap_path = joinPath(map_directory_, "submaps/" + formatIndex(record.index) + ".pcd");
      if (pcl::io::loadPCDFile(submap_path, *submap) != 0)
      {
        RCLCPP_ERROR(get_logger(), "Failed to load submap %s", submap_path.c_str());
        return false;
      }
      submaps_[record.index] = submap;
    }

    return map_descriptor_count_ > static_cast<size_t>(knn_candidates_ + 2) && !submaps_.empty();
  }

  // 执行一次重定位周期：输入检查、描述子候选检索、ICP 精配准、发布 TF/里程计/调试点云。
  void process()
  {
    if (!map_loaded_)
    {
      publishStatus("failed map_not_loaded");
      return;
    }
    if (!latest_scan_ || !latest_odom_)
    {
      publishStatus("waiting_for_scan_or_odom");
      return;
    }

    pcl::PointCloud<PointT>::Ptr scan(new pcl::PointCloud<PointT>());
    pcl::fromROSMsg(*latest_scan_, *scan);
    // 点数过少时描述子和 ICP 都不稳定，提前失败比输出错误位姿更安全。
    if (static_cast<int>(scan->size()) < min_scan_points_)
    {
      publishStatus("failed scan_too_small points=" + std::to_string(scan->size()));
      return;
    }

    pcl::PointCloud<PointT>::Ptr scan_ds(new pcl::PointCloud<PointT>());
    pcl::VoxelGrid<PointT> voxel;
    voxel.setLeafSize(voxel_leaf_size_, voxel_leaf_size_, voxel_leaf_size_);
    voxel.setInputCloud(scan);
    voxel.filter(*scan_ds);
    // 降采样减少 ICP 计算量，但仍要求保留足够几何结构。
    if (static_cast<int>(scan_ds->size()) < min_scan_points_)
    {
      publishStatus("failed scan_ds_too_small points=" + std::to_string(scan_ds->size()));
      return;
    }

    const int query_index = next_query_index_++;
    // 在线点云生成 Lidar-Iris 描述子，并临时追加到 descriptor_ 的查询集合中。
    const auto descriptor_values = descriptor_->makeAndSaveDescriptorAndKey(*scan_ds, 1, query_index);
    if (descriptor_values.empty())
    {
      publishStatus("failed descriptor_empty");
      return;
    }

    const int current_ptr = descriptor_->getSize(-1) - 1;
    // 用刚加入的在线描述子检索离线地图库，返回最像的地图描述子位置和列偏移。
    const auto match = descriptor_->detectInterLoopClosureID(current_ptr);
    if (match.first < 0)
    {
      publishStatus("failed descriptor_no_match");
      return;
    }

    const auto matched_pair = descriptor_->getIndex(match.first);
    const int matched_keyframe = matched_pair.second;
    // 匹配结果只给关键帧编号，真正配准还需要拿到该关键帧的全局位姿和对应子地图点云。
    const auto keyframe_it = keyframe_by_index_.find(matched_keyframe);
    const auto submap_it = submaps_.find(matched_keyframe);
    if (keyframe_it == keyframe_by_index_.end() || submap_it == submaps_.end())
    {
      publishStatus("failed matched_keyframe_missing keyframe=" + std::to_string(matched_keyframe));
      return;
    }

    // Lidar-Iris 提供粗略 yaw 偏移；叠加到地图关键帧位姿后作为 ICP 初值，降低局部最优风险。
    const float yaw_bias = lidarIrisYawBias(match.second);
    const Eigen::Matrix4f initial_guess = poseWithYawBiasToMatrix(keyframe_it->second, yaw_bias);

    pcl::IterativeClosestPoint<PointT, PointT> icp;
    icp.setMaxCorrespondenceDistance(icp_max_correspondence_distance_);
    icp.setMaximumIterations(icp_max_iterations_);
    icp.setTransformationEpsilon(1e-6);
    icp.setEuclideanFitnessEpsilon(1e-6);
    icp.setRANSACIterations(0);
    icp.setInputSource(scan_ds);
    icp.setInputTarget(submap_it->second);

    pcl::PointCloud<PointT>::Ptr aligned(new pcl::PointCloud<PointT>());
    // ICP 把当前扫描从机体系/当前帧坐标变换到匹配子地图所在的世界坐标。
    icp.align(*aligned, initial_guess);
    const double fitness = icp.getFitnessScore();
    // fitness 越小表示对应点平均距离越小；超过阈值说明描述子候选或 ICP 收敛结果不可信。
    if (!icp.hasConverged() || fitness > fitness_score_threshold_)
    {
      publishStatus(
        "failed icp keyframe=" + std::to_string(matched_keyframe) +
        " fitness=" + std::to_string(fitness));
      return;
    }

    // PCL 返回 source -> target 的最终变换，这里即当前 body 在 world 下的位姿估计。
    const Eigen::Matrix4f world_to_body = icp.getFinalTransformation();

    const rclcpp::Time stamp = latest_scan_->header.stamp;
    publishRelocalizedOdometry(world_to_body, stamp);
    publishDebugClouds(*aligned, *submap_it->second, stamp);
    publishStatus(
      "success keyframe=" + std::to_string(matched_keyframe) +
      " fitness=" + std::to_string(fitness) +
      " yaw_bias=" + std::to_string(yaw_bias));
  }

  // 将 Lidar-Iris 的列偏移结果转换为 yaw 初值，供 ICP 初始位姿使用。
  float lidarIrisYawBias(const float raw_bias) const
  {
    // float yaw = (raw_bias + 1.0f) * 2.0f * static_cast<float>(M_PI) / 60.0f;
    float yaw = raw_bias * 2.0f * static_cast<float>(M_PI) / static_cast<float>(iris_column_);
    if (yaw > static_cast<float>(M_PI))
    {
      yaw -= 2.0f * static_cast<float>(M_PI);
    }
    return yaw;
  }

  std::string normalizedChildFrame(const std::string &frame) const
  {
    // ROS2 的 child_frame_id 通常不以 '/' 开头；有 namespace 时补上机器人命名空间。
    if (!frame.empty() && frame[0] == '/')
    {
      return frame.substr(1);
    }
    const std::string ns = get_namespace();
    if (ns.size() > 1 && ns[0] == '/')
    {
      return ns.substr(1) + "/" + frame;
    }
    return frame;
  }

  // 发布当前点云在地图坐标系下的重定位位姿。
  void publishRelocalizedOdometry(const Eigen::Matrix4f &world_to_body, const rclcpp::Time &stamp)
  {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = world_frame_;
    odom.child_frame_id = normalizedChildFrame(body_frame_);
    odom.pose.pose.position.x = world_to_body(0, 3);
    odom.pose.pose.position.y = world_to_body(1, 3);
    odom.pose.pose.position.z = 0;
    Eigen::Quaternionf q(world_to_body.block<3, 3>(0, 0));
    q.normalize();
    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    odom.pose.pose.orientation.w = q.w();
    odom_pub_->publish(odom);
    // 控制台额外打印位置，方便飞行现场快速确认重定位是否跳到合理区域。
    RCLCPP_INFO(
    get_logger(),
    "Relocalized world position: x=%.3f y=%.3f z=%.3f",
    world_to_body(0, 3),
    world_to_body(1, 3),
    world_to_body(2, 3));

  }

  // 有订阅者时才发布对齐后的当前帧和匹配到的子地图，减少无订阅时的转换开销。
  void publishDebugClouds(
    const pcl::PointCloud<PointT> &aligned,
    const pcl::PointCloud<PointT> &submap,
    const rclcpp::Time &stamp)
  {
    if (aligned_scan_pub_->get_subscription_count() > 0)
    {
      sensor_msgs::msg::PointCloud2 msg;
      pcl::toROSMsg(aligned, msg);
      msg.header.stamp = stamp;
      msg.header.frame_id = world_frame_;
      aligned_scan_pub_->publish(msg);
    }
    if (submap_pub_->get_subscription_count() > 0)
    {
      sensor_msgs::msg::PointCloud2 msg;
      pcl::toROSMsg(submap, msg);
      msg.header.stamp = stamp;
      msg.header.frame_id = world_frame_;
      submap_pub_->publish(msg);
    }
  }

  // 发布简短状态字符串，便于 ros2 topic echo 和现场调参排查。
  void publishStatus(const std::string &text)
  {
    std_msgs::msg::String msg;
    msg.data = text;
    status_pub_->publish(msg);
  }

  // 参数
  std::string map_directory_;
  std::string scan_topic_;
  std::string odom_topic_;
  std::string world_frame_;
  std::string odom_frame_;
  std::string body_frame_;
  double process_interval_s_ = 1.0;
  int min_scan_points_ = 300;
  double voxel_leaf_size_ = 0.2;
  double icp_max_correspondence_distance_ = 2.0;
  int icp_max_iterations_ = 80;
  double fitness_score_threshold_ = 0.2;
  double descriptor_distance_threshold_ = 0.35;
  int knn_candidates_ = 6;
  int match_mode_ = 2;
  int iris_row_ = 80;
  int iris_column_ = 360;
  int n_scan_ = 4;

  // 地图缓存
  bool map_loaded_ = false;
  size_t map_descriptor_count_ = 0;
  // 在线查询 index 从较大值开始，避免和离线地图关键帧 index 冲突。
  int next_query_index_ = 1000000;

  // descriptor_ 是 Lidar-Iris 检索库；keyframes_/submaps_ 是 ICP 初值和目标点云缓存。
  std::unique_ptr<lidar_iris_descriptor> descriptor_;
  std::vector<KeyframeRecord> keyframes_;
  std::unordered_map<int, KeyframeRecord> keyframe_by_index_;
  std::unordered_map<int, pcl::PointCloud<PointT>::Ptr> submaps_;

  // 最新输入
  sensor_msgs::msg::PointCloud2::SharedPtr latest_scan_;
  nav_msgs::msg::Odometry::SharedPtr latest_odom_;

  // ROS 通信对象
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr aligned_scan_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr submap_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RelocalizationNode>());
  rclcpp::shutdown();
  return 0;
}
