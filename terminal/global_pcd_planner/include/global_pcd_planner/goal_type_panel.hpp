#ifndef GLOBAL_PCD_PLANNER__GOAL_TYPE_PANEL_HPP_
#define GLOBAL_PCD_PLANNER__GOAL_TYPE_PANEL_HPP_

#include <memory>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <drone_task_interfaces/msg/goal_with_type.hpp>

class QComboBox;
class QLabel;
class QTimer;

class GoalTypePanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit GoalTypePanel(QWidget *parent = nullptr);
  ~GoalTypePanel() override;

private:
  void publishGoalWithType(const geometry_msgs::msg::PoseStamped &msg);

  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  std::vector<rclcpp::Publisher<drone_task_interfaces::msg::GoalWithType>::SharedPtr> gwt_pubs_;

  QComboBox *drone_combo_;
  QComboBox *goal_type_combo_;
  QComboBox *interrupt_mode_combo_;
  QLabel *status_label_;
  QTimer *spin_timer_;
};

#endif  // GLOBAL_PCD_PLANNER__GOAL_TYPE_PANEL_HPP_
