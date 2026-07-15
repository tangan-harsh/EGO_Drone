#include <QComboBox>
#include <QLabel>
#include <QTimer>
#include <QVBoxLayout>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <drone_task_interfaces/msg/goal_with_type.hpp>
#include <pluginlib/class_list_macros.hpp>

#include "global_pcd_planner/goal_type_panel.hpp"

GoalTypePanel::GoalTypePanel(QWidget *parent)
: rviz_common::Panel(parent)
{
  node_ = std::make_shared<rclcpp::Node>(
      "goal_type_panel", rclcpp::NodeOptions().use_intra_process_comms(false));

  goal_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/move_base_simple/goal", rclcpp::QoS(10).reliable(),
      [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        publishGoalWithType(*msg);
      });

  gwt_pubs_.push_back(node_->create_publisher<drone_task_interfaces::msg::GoalWithType>(
      "/a/goal_with_type", rclcpp::QoS(10).reliable()));
  gwt_pubs_.push_back(node_->create_publisher<drone_task_interfaces::msg::GoalWithType>(
      "/b/goal_with_type", rclcpp::QoS(10).reliable()));

  auto *layout = new QVBoxLayout;

  layout->addWidget(new QLabel("目标飞机:"));
  drone_combo_ = new QComboBox;
  drone_combo_->addItem("a / drone_0", 0);
  drone_combo_->addItem("b / drone_1", 1);
  layout->addWidget(drone_combo_);

  layout->addSpacing(8);

  layout->addWidget(new QLabel("航点类型 (goal_type):"));
  goal_type_combo_ = new QComboBox;
  goal_type_combo_->addItem("0 - 正常航点 (NORMAL)", 0);
  goal_type_combo_->addItem("1 - 取物航点 (PICKUP)", 1);
  goal_type_combo_->addItem("2 - 放物航点 (PLACE)", 2);
  goal_type_combo_->addItem("3 - 降落航点 (LAND)", 3);
  layout->addWidget(goal_type_combo_);

  layout->addSpacing(8);

  layout->addWidget(new QLabel("中断模式 (interrupt_mode):"));
  interrupt_mode_combo_ = new QComboBox;
  interrupt_mode_combo_->addItem("0 - 排队 (QUEUE)", 0);
  interrupt_mode_combo_->addItem("1 - 抢断 (INTERRUPT)", 1);
  layout->addWidget(interrupt_mode_combo_);

  layout->addSpacing(12);

  status_label_ = new QLabel("就绪，选择目标飞机后在 RViz 中用 2D Nav Goal 点击目标位置");
  status_label_->setWordWrap(true);
  layout->addWidget(status_label_);

  layout->addStretch();
  setLayout(layout);

  spin_timer_ = new QTimer(this);
  connect(spin_timer_, &QTimer::timeout, [this]() {
    rclcpp::spin_some(node_);
  });
  spin_timer_->start(50);
}

GoalTypePanel::~GoalTypePanel()
{
  spin_timer_->stop();
}

void GoalTypePanel::publishGoalWithType(const geometry_msgs::msg::PoseStamped &msg)
{
  auto gwt = drone_task_interfaces::msg::GoalWithType();
  gwt.header.stamp = node_->now();
  gwt.header.frame_id = "world";
  gwt.goal = msg;
  gwt.goal_type = static_cast<uint8_t>(goal_type_combo_->currentData().toInt());
  gwt.dwell_time = 0.0;
  gwt.yaw_deg = -1.0;
  gwt.interrupt_mode = static_cast<uint8_t>(interrupt_mode_combo_->currentData().toInt());
  const int drone_index = drone_combo_->currentData().toInt();
  if (drone_index < 0 || drone_index >= static_cast<int>(gwt_pubs_.size())) {
    status_label_->setText("目标飞机选择无效，未发送目标");
    return;
  }
  gwt_pubs_[drone_index]->publish(gwt);

  status_label_->setText(
      QString("已发送到 %1: pos=(%2, %3, %4) | type=%5 | interrupt=%6")
          .arg(drone_combo_->currentText())
          .arg(msg.pose.position.x, 0, 'f', 2)
          .arg(msg.pose.position.y, 0, 'f', 2)
          .arg(msg.pose.position.z, 0, 'f', 2)
          .arg(gwt.goal_type)
          .arg(gwt.interrupt_mode));
}

PLUGINLIB_EXPORT_CLASS(GoalTypePanel, rviz_common::Panel)
