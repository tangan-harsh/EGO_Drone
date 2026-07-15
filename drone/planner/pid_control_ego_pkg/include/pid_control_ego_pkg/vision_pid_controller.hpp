#ifndef PID_CONTROL_PKG__VISION_PID_CONTROLLER_HPP_
#define PID_CONTROL_PKG__VISION_PID_CONTROLLER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <quadrotor_msgs/msg/position_command.hpp>
#include <drone_task_interfaces/msg/vision_detect_result.hpp>

namespace pid_control_pkg
{

class VisionPIDController
{
public:
  explicit VisionPIDController(rclcpp::Node::SharedPtr parent_node);

  quadrotor_msgs::msg::PositionCommand processControl(double dt);

  bool hasTarget() const { return has_target_; }

  float getTargetCx() const { return target_cx_; }
  float getTargetCy() const { return target_cy_; }
  double getImageCx() const { return image_cx_; }
  double getImageCy() const { return image_cy_; }

private:
  void visionResultCallback(const drone_task_interfaces::msg::VisionDetectResult::SharedPtr msg);

  rclcpp::Node::SharedPtr parent_node_;
  rclcpp::Subscription<drone_task_interfaces::msg::VisionDetectResult>::SharedPtr vision_sub_;

  double kp_vision_xy_;
  double kd_vision_xy_;
  double max_vision_vel_;
  double min_vision_vel_;
  double vision_deadband_px_;
  double derivative_filter_alpha_;
  double image_cx_;
  double image_cy_;
  double pixel_to_meter_scale_;
  double prev_pixel_dist_;
  double prev_derivative_dist_;
  bool derivative_initialized_;

  bool has_target_;
  float target_cx_, target_cy_;
};

}  // namespace pid_control_pkg

#endif  // PID_CONTROL_PKG__VISION_PID_CONTROLLER_HPP_
