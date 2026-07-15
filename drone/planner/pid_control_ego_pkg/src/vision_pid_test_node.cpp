#include "pid_control_ego_pkg/vision_pid_controller.hpp"

#include <rclcpp/rclcpp.hpp>
#include <quadrotor_msgs/msg/position_command.hpp>

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("vision_pid_test");

  auto pid = std::make_shared<pid_control_pkg::VisionPIDController>(node);

  auto pub = node->create_publisher<quadrotor_msgs::msg::PositionCommand>(
    "test/vision_pos_cmd", rclcpp::QoS(10).reliable());

  rclcpp::TimerBase::SharedPtr timer =
    node->create_wall_timer(std::chrono::milliseconds(20), [&]() {
      auto cmd = pid->processControl(0.02);
      pub->publish(cmd);

      RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 500,
        "target: cx=%.0f cy=%.0f | err: dx=%.0f dy=%.0f | vel: vx=%.3f vy=%.3f",
        pid->getTargetCx(), pid->getTargetCy(),
        pid->getTargetCx() - 320.0f, pid->getTargetCy() - 240.0f,
        cmd.velocity.x, cmd.velocity.y);
    });

  RCLCPP_INFO(node->get_logger(),
    "VisionPID test node started. Subscribing vision/result, publishing test/vision_pos_cmd");
  RCLCPP_INFO(node->get_logger(),
    "Move the drone by hand. Watch velocity respond to bbox pixel errors.");

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
