#include "pid_control_ego_pkg/vision_pid_controller.hpp"
#include <algorithm>
#include <cmath>

namespace pid_control_pkg
{

VisionPIDController::VisionPIDController(rclcpp::Node::SharedPtr parent_node)
: parent_node_(parent_node),
  kp_vision_xy_(0.008),
  kd_vision_xy_(0.0),
  max_vision_vel_(0.10),
  min_vision_vel_(0.0),
  vision_deadband_px_(0.0),
  derivative_filter_alpha_(0.75),
  image_cx_(320.0),
  image_cy_(320.0),
  pixel_to_meter_scale_(0.04),
  prev_pixel_dist_(0.0),
  prev_derivative_dist_(0.0),
  derivative_initialized_(false),
  has_target_(false)
{
  parent_node_->declare_parameter("vision/kp_vision_xy", 0.008);
  parent_node_->declare_parameter("vision/kd_vision_xy", 0.0);
  parent_node_->declare_parameter("vision/max_vision_vel", 0.10);
  parent_node_->declare_parameter("vision/min_vision_vel", 0.0);
  parent_node_->declare_parameter("vision/vision_deadband_px", 0.0);
  parent_node_->declare_parameter("vision/derivative_filter_alpha", 0.75);
  parent_node_->declare_parameter("vision/image_cx", 320.0);
  parent_node_->declare_parameter("vision/image_cy", 240.0);
  parent_node_->declare_parameter("vision/pixel_to_meter_scale", 0.04);

  parent_node_->get_parameter("vision/kp_vision_xy", kp_vision_xy_);
  parent_node_->get_parameter("vision/kd_vision_xy", kd_vision_xy_);
  parent_node_->get_parameter("vision/max_vision_vel", max_vision_vel_);
  parent_node_->get_parameter("vision/min_vision_vel", min_vision_vel_);
  parent_node_->get_parameter("vision/vision_deadband_px", vision_deadband_px_);
  parent_node_->get_parameter("vision/derivative_filter_alpha", derivative_filter_alpha_);
  parent_node_->get_parameter("vision/image_cx", image_cx_);
  parent_node_->get_parameter("vision/image_cy", image_cy_);
  parent_node_->get_parameter("vision/pixel_to_meter_scale", pixel_to_meter_scale_);

  derivative_filter_alpha_ = std::clamp(derivative_filter_alpha_, 0.0, 1.0);
  min_vision_vel_ = std::max(0.0, min_vision_vel_);
  vision_deadband_px_ = std::max(0.0, vision_deadband_px_);

  vision_sub_ = parent_node_->create_subscription<drone_task_interfaces::msg::VisionDetectResult>(
    "vision/result", rclcpp::QoS(10).best_effort(),
    std::bind(&VisionPIDController::visionResultCallback, this, std::placeholders::_1));

  RCLCPP_INFO(parent_node_->get_logger(), "VisionPIDController initialized (vision/result mode)");
}

void VisionPIDController::visionResultCallback(const drone_task_interfaces::msg::VisionDetectResult::SharedPtr msg)
{
  if (msg->detected || msg->qr_detected) {
    target_cx_ = static_cast<float>(msg->bbox_center_x);
    target_cy_ = static_cast<float>(msg->bbox_center_y);
    has_target_ = true;
  } else {
    has_target_ = false;
    derivative_initialized_ = false;
  }
}

quadrotor_msgs::msg::PositionCommand VisionPIDController::processControl(double /*dt*/)
{
  quadrotor_msgs::msg::PositionCommand pos_cmd;
  pos_cmd.header.stamp = parent_node_->now();
  pos_cmd.header.frame_id = "body";

  pos_cmd.position.x = 0;
  pos_cmd.position.y = 0;
  pos_cmd.position.z = 0;
  pos_cmd.acceleration.x = 0;
  pos_cmd.acceleration.y = 0;
  pos_cmd.acceleration.z = 0;
  pos_cmd.yaw = 0;
  pos_cmd.yaw_dot = 0;
  pos_cmd.trajectory_flag = quadrotor_msgs::msg::PositionCommand::TRAJECTORY_STATUS_READY;

  if (!has_target_) {
    pos_cmd.velocity.x = 0;
    pos_cmd.velocity.y = 0;
    pos_cmd.velocity.z = 0;
    derivative_initialized_ = false;
    return pos_cmd;
  }

  const double pixel_error_x = static_cast<double>(target_cx_) - image_cx_;
  const double pixel_error_y = static_cast<double>(target_cy_) - image_cy_;
  const double pixel_dist = std::hypot(pixel_error_x, pixel_error_y);

  if (pixel_dist <= vision_deadband_px_) {
    prev_pixel_dist_ = pixel_dist;
    prev_derivative_dist_ = 0.0;
    derivative_initialized_ = true;
    pos_cmd.velocity.x = 0;
    pos_cmd.velocity.y = 0;
    pos_cmd.velocity.z = 0;
    return pos_cmd;
  }

  double d_dist = 0.0;
  if (derivative_initialized_) {
    d_dist = pixel_dist - prev_pixel_dist_;
  } else {
    derivative_initialized_ = true;
  }
  const double d_filtered =
    derivative_filter_alpha_ * prev_derivative_dist_ +
    (1.0 - derivative_filter_alpha_) * d_dist;
  prev_pixel_dist_ = pixel_dist;
  prev_derivative_dist_ = d_filtered;

  double radial_vel =
    (kp_vision_xy_ * pixel_dist + kd_vision_xy_ * d_filtered) * pixel_to_meter_scale_;
  if (radial_vel > 0.0 && radial_vel < min_vision_vel_) {
    radial_vel = min_vision_vel_;
  }
  radial_vel = std::clamp(radial_vel, 0.0, max_vision_vel_);

  const double unit_x = pixel_error_x / pixel_dist;
  const double unit_y = pixel_error_y / pixel_dist;
  double vel_pixel_x = radial_vel * unit_x;
  double vel_pixel_y = radial_vel * unit_y;

  const double vel_norm = std::hypot(vel_pixel_x, vel_pixel_y);
  if (vel_norm > max_vision_vel_) {
    const double scale = max_vision_vel_ / vel_norm;
    vel_pixel_x *= scale;
    vel_pixel_y *= scale;
  }

  pos_cmd.velocity.x = -vel_pixel_y;
  pos_cmd.velocity.y = -vel_pixel_x;
  pos_cmd.velocity.z = 0;

  return pos_cmd;
}

}  // namespace pid_control_pkg

