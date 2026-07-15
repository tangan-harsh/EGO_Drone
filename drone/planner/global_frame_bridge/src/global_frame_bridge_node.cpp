#include <Eigen/Geometry>

#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_ros/transform_broadcaster.h>

namespace
{

Eigen::Isometry3d odomToIsometry(const nav_msgs::msg::Odometry &odom)
{
  Eigen::Quaterniond q(
    odom.pose.pose.orientation.w,
    odom.pose.pose.orientation.x,
    odom.pose.pose.orientation.y,
    odom.pose.pose.orientation.z);
  q.normalize();

  Eigen::Isometry3d tf = Eigen::Isometry3d::Identity();
  tf.linear() = q.toRotationMatrix();
  tf.translation() = Eigen::Vector3d(
    odom.pose.pose.position.x,
    odom.pose.pose.position.y,
    odom.pose.pose.position.z);
  return tf;
}

Eigen::Isometry3d xyzRpyToIsometry(
  const double x, const double y, const double z,
  const double roll, const double pitch, const double yaw)
{
  Eigen::Isometry3d tf = Eigen::Isometry3d::Identity();
  tf.translation() = Eigen::Vector3d(x, y, z);
  tf.linear() =
    (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
     Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
     Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
      .toRotationMatrix();
  return tf;
}

void fillPoseFromIsometry(const Eigen::Isometry3d &tf, nav_msgs::msg::Odometry &odom)
{
  Eigen::Quaterniond q(tf.linear());
  q.normalize();
  odom.pose.pose.position.x = tf.translation().x();
  odom.pose.pose.position.y = tf.translation().y();
  odom.pose.pose.position.z = tf.translation().z();
  odom.pose.pose.orientation.x = q.x();
  odom.pose.pose.orientation.y = q.y();
  odom.pose.pose.orientation.z = q.z();
  odom.pose.pose.orientation.w = q.w();
}

Eigen::Isometry3d poseToIsometry(const geometry_msgs::msg::Pose &pose)
{
  Eigen::Quaterniond q(
    pose.orientation.w,
    pose.orientation.x,
    pose.orientation.y,
    pose.orientation.z);
  q.normalize();

  Eigen::Isometry3d tf = Eigen::Isometry3d::Identity();
  tf.linear() = q.toRotationMatrix();
  tf.translation() = Eigen::Vector3d(
    pose.position.x,
    pose.position.y,
    pose.position.z);
  return tf;
}

void fillPoseFromIsometry(const Eigen::Isometry3d &tf, geometry_msgs::msg::Pose &pose)
{
  Eigen::Quaterniond q(tf.linear());
  q.normalize();
  pose.position.x = tf.translation().x();
  pose.position.y = tf.translation().y();
  pose.position.z = tf.translation().z();
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  pose.orientation.w = q.w();
}

}  // namespace

class GlobalFrameBridge : public rclcpp::Node
{
public:
  GlobalFrameBridge()
  : Node("global_frame_bridge_node")
  {
    declareParameters();
    readParameters();

    if (use_static_transform_) {
      world_T_camera_init_ = xyzRpyToIsometry(
        static_x_, static_y_, static_z_,
        static_roll_, static_pitch_, static_yaw_);
      has_world_T_camera_init_ = true;
      RCLCPP_WARN(
        get_logger(),
        "Using static T_%s_%s. Relocalized odometry will not be required.",
        world_frame_.c_str(), camera_init_frame_.c_str());
    }

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    const auto qos = rclcpp::QoS(10).best_effort();
    local_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "local_odom", qos,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        handleLocalOdom(msg, false);
      });
    local_odom_high_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "local_odom_high", qos,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        handleLocalOdom(msg, true);
      });
    relocalized_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "relocalized_odom", qos,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        handleRelocalizedOdom(msg);
      });
    local_cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "local_cloud", rclcpp::QoS(2).best_effort(),
      [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        handleLocalCloud(msg);
      });
    local_path_sub_ = create_subscription<nav_msgs::msg::Path>(
      "local_path", qos,
      [this](const nav_msgs::msg::Path::SharedPtr msg) {
        handleLocalPath(msg);
      });

    odom_world_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom_world", qos);
    odom_high_world_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom_high_world", qos);
    cloud_world_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "cloud_world", rclcpp::QoS(2).best_effort());
    path_world_pub_ = create_publisher<nav_msgs::msg::Path>("path_world", qos);

    tf_timer_ = create_wall_timer(
      std::chrono::seconds(1),
      [this]() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (has_world_T_camera_init_) {
          publishStaticLikeTf(now());
        }
      });
  }

private:
  void declareParameters()
  {
    declare_parameter<std::string>("world_frame", "world");
    declare_parameter<std::string>("camera_init_frame", "camera_init");
    declare_parameter<std::string>("body_frame", "body");
    declare_parameter<bool>("lock_transform", true);
    declare_parameter<bool>("use_static_transform", false);
    declare_parameter<bool>("publish_tf", true);
    declare_parameter<double>("static_transform.x", 0.0);
    declare_parameter<double>("static_transform.y", 0.0);
    declare_parameter<double>("static_transform.z", 0.0);
    declare_parameter<double>("static_transform.roll", 0.0);
    declare_parameter<double>("static_transform.pitch", 0.0);
    declare_parameter<double>("static_transform.yaw", 0.0);
  }

  void readParameters()
  {
    world_frame_ = get_parameter("world_frame").as_string();
    camera_init_frame_ = get_parameter("camera_init_frame").as_string();
    body_frame_ = get_parameter("body_frame").as_string();
    lock_transform_ = get_parameter("lock_transform").as_bool();
    use_static_transform_ = get_parameter("use_static_transform").as_bool();
    publish_tf_ = get_parameter("publish_tf").as_bool();
    static_x_ = get_parameter("static_transform.x").as_double();
    static_y_ = get_parameter("static_transform.y").as_double();
    static_z_ = get_parameter("static_transform.z").as_double();
    static_roll_ = get_parameter("static_transform.roll").as_double();
    static_pitch_ = get_parameter("static_transform.pitch").as_double();
    static_yaw_ = get_parameter("static_transform.yaw").as_double();
  }

  void handleRelocalizedOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);

    if (use_static_transform_) {
      return;
    }
    if (lock_transform_ && has_world_T_camera_init_) {
      return;
    }
    if (!latest_local_odom_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Waiting for local odometry before computing T_%s_%s.",
        world_frame_.c_str(), camera_init_frame_.c_str());
      return;
    }

    const Eigen::Isometry3d world_T_body = odomToIsometry(*msg);
    const Eigen::Isometry3d camera_init_T_body = odomToIsometry(*latest_local_odom_);
    // world_T_camera_init_ = world_T_body * camera_init_T_body.inverse();
    
    world_T_camera_init_ = Eigen::Isometry3d::Identity();
    world_T_camera_init_.translation() =
    world_T_body.translation() - camera_init_T_body.translation();
    world_T_camera_init_.translation().z() = 0.0;

    has_world_T_camera_init_ = true;
    publishStaticLikeTf(msg->header.stamp);

    RCLCPP_WARN(
      get_logger(),
      "Computed T_%s_%s: xyz=[%.3f %.3f %.3f]. %s",
      world_frame_.c_str(),
      camera_init_frame_.c_str(),
      world_T_camera_init_.translation().x(),
      world_T_camera_init_.translation().y(),
      world_T_camera_init_.translation().z(),
      lock_transform_ ? "Transform locked." : "Transform will keep updating.");
  }

  void handleLocalOdom(const nav_msgs::msg::Odometry::SharedPtr msg, const bool high_rate)
  {
    Eigen::Isometry3d world_T_camera_init;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!high_rate) {
        latest_local_odom_ = msg;
      }
      if (!has_world_T_camera_init_) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "No T_%s_%s yet; odometry not published.",
          world_frame_.c_str(), camera_init_frame_.c_str());
        return;
      }
      world_T_camera_init = world_T_camera_init_;
    }

    nav_msgs::msg::Odometry out = *msg;
    out.header.frame_id = world_frame_;
    out.child_frame_id = body_frame_;

    const Eigen::Isometry3d camera_init_T_body = odomToIsometry(*msg);
    fillPoseFromIsometry(world_T_camera_init * camera_init_T_body, out);

    const Eigen::Matrix3d world_R_camera_init = world_T_camera_init.linear();
    const Eigen::Vector3d linear_local(
      msg->twist.twist.linear.x,
      msg->twist.twist.linear.y,
      msg->twist.twist.linear.z);
    const Eigen::Vector3d angular_local(
      msg->twist.twist.angular.x,
      msg->twist.twist.angular.y,
      msg->twist.twist.angular.z);
    const Eigen::Vector3d linear_world = world_R_camera_init * linear_local;
    const Eigen::Vector3d angular_world = world_R_camera_init * angular_local;
    out.twist.twist.linear.x = linear_world.x();
    out.twist.twist.linear.y = linear_world.y();
    out.twist.twist.linear.z = linear_world.z();
    out.twist.twist.angular.x = angular_world.x();
    out.twist.twist.angular.y = angular_world.y();
    out.twist.twist.angular.z = angular_world.z();

    if (high_rate) {
      odom_high_world_pub_->publish(out);
    } else {
      odom_world_pub_->publish(out);
    }
  }

  void handleLocalCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    Eigen::Isometry3d world_T_camera_init;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!has_world_T_camera_init_) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "No T_%s_%s yet; cloud not published.",
          world_frame_.c_str(), camera_init_frame_.c_str());
        return;
      }
      world_T_camera_init = world_T_camera_init_;
    }

    sensor_msgs::msg::PointCloud2 out = *msg;
    out.header.frame_id = world_frame_;

    try {
      sensor_msgs::PointCloud2Iterator<float> iter_x(out, "x");
      sensor_msgs::PointCloud2Iterator<float> iter_y(out, "y");
      sensor_msgs::PointCloud2Iterator<float> iter_z(out, "z");
      for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
        Eigen::Vector3d p_local(*iter_x, *iter_y, *iter_z);
        Eigen::Vector3d p_world = world_T_camera_init * p_local;
        *iter_x = static_cast<float>(p_world.x());
        *iter_y = static_cast<float>(p_world.y());
        *iter_z = static_cast<float>(p_world.z());
      }
    } catch (const std::runtime_error &ex) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Failed to transform cloud: %s", ex.what());
      return;
    }

    cloud_world_pub_->publish(out);
  }

  void handleLocalPath(const nav_msgs::msg::Path::SharedPtr msg)
  {
    Eigen::Isometry3d world_T_camera_init;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!has_world_T_camera_init_) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "No T_%s_%s yet; path not published.",
          world_frame_.c_str(), camera_init_frame_.c_str());
        return;
      }
      world_T_camera_init = world_T_camera_init_;
    }

    nav_msgs::msg::Path out = *msg;
    out.header.frame_id = world_frame_;
    for (auto &pose_stamped : out.poses) {
      pose_stamped.header.frame_id = world_frame_;
      fillPoseFromIsometry(world_T_camera_init * poseToIsometry(pose_stamped.pose), pose_stamped.pose);
    }
    path_world_pub_->publish(out);
  }

  void publishStaticLikeTf(const rclcpp::Time &stamp)
  {
    if (!publish_tf_) {
      return;
    }
    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = stamp;
    tf_msg.header.frame_id = world_frame_;
    tf_msg.child_frame_id = camera_init_frame_;
    tf_msg.transform.translation.x = world_T_camera_init_.translation().x();
    tf_msg.transform.translation.y = world_T_camera_init_.translation().y();
    tf_msg.transform.translation.z = world_T_camera_init_.translation().z();
    Eigen::Quaterniond q(world_T_camera_init_.linear());
    q.normalize();
    tf_msg.transform.rotation.x = q.x();
    tf_msg.transform.rotation.y = q.y();
    tf_msg.transform.rotation.z = q.z();
    tf_msg.transform.rotation.w = q.w();
    tf_broadcaster_->sendTransform(tf_msg);
  }

  std::mutex mutex_;
  bool has_world_T_camera_init_{false};
  bool lock_transform_{true};
  bool use_static_transform_{false};
  bool publish_tf_{true};
  double static_x_{0.0};
  double static_y_{0.0};
  double static_z_{0.0};
  double static_roll_{0.0};
  double static_pitch_{0.0};
  double static_yaw_{0.0};
  std::string world_frame_;
  std::string camera_init_frame_;
  std::string body_frame_;
  Eigen::Isometry3d world_T_camera_init_{Eigen::Isometry3d::Identity()};
  nav_msgs::msg::Odometry::SharedPtr latest_local_odom_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr local_odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr local_odom_high_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr relocalized_odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr local_cloud_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr local_path_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_world_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_high_world_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_world_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_world_pub_;
  rclcpp::TimerBase::SharedPtr tf_timer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GlobalFrameBridge>());
  rclcpp::shutdown();
  return 0;
}
