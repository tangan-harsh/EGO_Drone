#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <sstream>
#include <std_msgs/msg/bool.hpp>
#include <string>
#include <thread>
#include <traj_utils/msg/electromagnet_cmd.hpp>

namespace fs = std::filesystem;
using namespace std::chrono_literals;

class ElectromagnetControlNode : public rclcpp::Node
{
public:
  ElectromagnetControlNode() : Node("electromagnet_control"), electromagnet_enabled_(false)
  {
    gpio_pin_ = declare_parameter<int>("gpio_pin", 9);
    gpio_active_low_ = declare_parameter<bool>("gpio_active_low", true);
    pwm_chip_ = declare_parameter<std::string>("pwm_chip", "/sys/class/pwm/pwmchip1");
    pwm_channel_ = declare_parameter<int>("pwm_channel", 0);
    servo_min_angle_deg_ = declare_parameter<double>("servo_min_angle_deg", 0.0);
    servo_max_angle_deg_ = declare_parameter<double>("servo_max_angle_deg", 180.0);
    servo_min_pulse_ns_ = declare_parameter<int>("servo_min_pulse_ns", 500000);
    servo_max_pulse_ns_ = declare_parameter<int>("servo_max_pulse_ns", 2500000);
    servo_period_ns_ = declare_parameter<int>("servo_period_ns", 20000000);
    servo_home_angle_deg_ = declare_parameter<double>("servo_home_angle_deg", 160.0);
    servo_pick_angle_deg_ = declare_parameter<double>("servo_pick_angle_deg", 110.0);
    servo_step_deg_ = declare_parameter<double>("servo_step_deg", 2.0);
    servo_step_delay_ms_ = declare_parameter<int>("servo_step_delay_ms", 50);
    magnet_pick_action_delay_ms_ = declare_parameter<int>("magnet_pick_action_delay_ms", 1000);
    magnet_place_action_delay_ms_ = declare_parameter<int>("magnet_place_action_delay_ms", 1000);

    cmd_sub_ = create_subscription<traj_utils::msg::ElectromagnetCmd>(
        "electromagnet/cmd", 10,
        std::bind(&ElectromagnetControlNode::cmdCallback, this, std::placeholders::_1));

    status_pub_ = create_publisher<std_msgs::msg::Bool>("electromagnet/status", 10);

    initializeHardware();

    RCLCPP_INFO(get_logger(), "ElectromagnetControlNode initialized (hardware mode)");
    RCLCPP_INFO(get_logger(), "Subscribe: electromagnet/cmd");
    RCLCPP_INFO(get_logger(), "Publish:   electromagnet/status");
    RCLCPP_INFO(get_logger(), "GPIO%d active %s, PWM: %s/pwm%d",
                gpio_pin_, gpio_active_low_ ? "low" : "high",
                pwm_chip_.c_str(), pwm_channel_);
  }

  ~ElectromagnetControlNode() override
  {
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      shutting_down_ = true;
      has_pending_target_ = true;
    }
    command_cv_.notify_all();
    if (worker_thread_.joinable()) {
      worker_thread_.join();
    }
  }

private:
  void cmdCallback(const traj_utils::msg::ElectromagnetCmd::SharedPtr msg)
  {
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      pending_target_ = msg->enable;
      has_pending_target_ = true;
      if (!worker_running_) {
        worker_running_ = true;
        worker_thread_ = std::thread(&ElectromagnetControlNode::processCommands, this);
      }
    }
    command_cv_.notify_all();
    RCLCPP_INFO(get_logger(), "Queued electromagnet command: %s", msg->enable ? "enable" : "disable");
  }

  void processCommands()
  {
    while (rclcpp::ok()) {
      bool target = false;
      {
        std::unique_lock<std::mutex> lock(command_mutex_);
        command_cv_.wait(lock, [this]() { return has_pending_target_ || shutting_down_; });
        if (shutting_down_) {
          worker_running_ = false;
          return;
        }
        target = pending_target_;
        has_pending_target_ = false;
      }

      // if (target == electromagnet_enabled_) {
      //   RCLCPP_INFO(get_logger(), "Electromagnet already %s; skipping sequence",
      //               target ? "enabled" : "disabled");
      //   publishStatus();
      //   continue;
      // }

      executeSequence(target);
    }

    std::lock_guard<std::mutex> lock(command_mutex_);
    worker_running_ = false;
  }

  void executeSequence(bool target_enabled)
  {
    RCLCPP_INFO(get_logger(), "Starting %s sequence", target_enabled ? "pickup" : "release");

      if(target_enabled)
  {
      if (!moveServoSlowly(servo_pick_angle_deg_)) {
        publishStatus();
        return;
      }
      
      sleepMs(magnet_pick_action_delay_ms_);

      if (!setMagnet(target_enabled)) {
        publishStatus();
        return;
      }

  }else{
      if (!setMagnet(target_enabled)) {
        publishStatus();
        return;
      }

      sleepMs(magnet_place_action_delay_ms_);

      if (!moveServoSlowly(servo_home_angle_deg_)) {
        publishStatus();
        return;
      }

  }

    electromagnet_enabled_ = target_enabled;
    publishStatus();
    RCLCPP_INFO(get_logger(), "%s sequence complete", target_enabled ? "Pickup" : "Release");
  }

  void initializeHardware()
  {
    std::string error;
    if (!prepareGpio(error)) {
      RCLCPP_ERROR(get_logger(), "GPIO init failed: %s", error.c_str());
    } else if (!setMagnet(false)) {
      RCLCPP_ERROR(get_logger(), "Failed to initialize electromagnet disabled");
    }

    if (!preparePwm(error)) {
      RCLCPP_ERROR(get_logger(), "PWM init failed: %s", error.c_str());
    } else if (!setServoAngle(servo_home_angle_deg_)) {
      RCLCPP_ERROR(get_logger(), "Failed to initialize servo to %.1f deg", servo_home_angle_deg_);
    } else {
      current_servo_angle_deg_ = servo_home_angle_deg_;
    }

    publishStatus();
  }

  bool moveServoSlowly(double target_angle)
  {
    if (!std::isfinite(current_servo_angle_deg_)) {
      current_servo_angle_deg_ = servo_home_angle_deg_;
    }

    const double direction = target_angle >= current_servo_angle_deg_ ? 1.0 : -1.0;
    const double step = std::abs(servo_step_deg_) * direction;
    if (step == 0.0) {
      return setServoAngle(target_angle);
    }

    while (rclcpp::ok() && direction * (target_angle - current_servo_angle_deg_) > 0.0) {
      const double remaining = target_angle - current_servo_angle_deg_;
      const double next_angle =
          std::abs(remaining) <= std::abs(step) ? target_angle : current_servo_angle_deg_ + step;
      if (!setServoAngle(next_angle)) {
        return false;
      }
      current_servo_angle_deg_ = next_angle;
      sleepMs(servo_step_delay_ms_);
    }

    return true;
  }

  bool setServoAngle(double angle_deg)
  {
    if (!std::isfinite(angle_deg) ||
        angle_deg < servo_min_angle_deg_ ||
        angle_deg > servo_max_angle_deg_) {
      RCLCPP_ERROR(get_logger(), "Servo angle %.2f out of range [%.2f, %.2f]",
                   angle_deg, servo_min_angle_deg_, servo_max_angle_deg_);
      return false;
    }

    std::string error;
    if (!preparePwm(error)) {
      RCLCPP_ERROR(get_logger(), "%s", error.c_str());
      return false;
    }

    const double span = servo_max_angle_deg_ - servo_min_angle_deg_;
    const double ratio = span == 0.0 ? 0.0 : (angle_deg - servo_min_angle_deg_) / span;
    const auto duty_ns = static_cast<int>(
        std::llround(servo_min_pulse_ns_ + ratio * (servo_max_pulse_ns_ - servo_min_pulse_ns_)));

    const auto path = pwmPath();
    if (!pwm_configured_) {
      std::string ignored_error;
      writeFile(path / "enable", "0", ignored_error);

      if (!writeFile(path / "duty_cycle", "0", error) ||
          !writeFile(path / "period", std::to_string(servo_period_ns_), error) ||
          !writeFile(path / "duty_cycle", std::to_string(duty_ns), error) ||
          !writeFile(path / "enable", "1", error)) {
        RCLCPP_ERROR(get_logger(), "%s", error.c_str());
        return false;
      }
      pwm_configured_ = true;
    } else {
      if (!writeFile(path / "duty_cycle", std::to_string(duty_ns), error)) {
        RCLCPP_ERROR(get_logger(), "%s", error.c_str());
        return false;
      }
    }

    RCLCPP_INFO(get_logger(), "Servo angle %.1f deg (duty %d ns)", angle_deg, duty_ns);
    return true;
  }

  bool setMagnet(bool enabled)
  {
    std::string error;
    if (!prepareGpio(error)) {
      RCLCPP_ERROR(get_logger(), "%s", error.c_str());
      return false;
    }

    const bool physical_high = gpio_active_low_ ? !enabled : enabled;
    if (!writeFile(gpioPath() / "value", physical_high ? "1" : "0", error)) {
      RCLCPP_ERROR(get_logger(), "%s", error.c_str());
      return false;
    }

    RCLCPP_INFO(get_logger(), "Electromagnet %s (GPIO%d physical %s)",
                enabled ? "enabled" : "disabled", gpio_pin_, physical_high ? "high" : "low");
    return true;
  }

  bool prepareGpio(std::string & error) const
  {
    const auto path = gpioPath();
    if (!fs::exists(path)) {
      if (!writeFile("/sys/class/gpio/export", std::to_string(gpio_pin_), error)) {
        return false;
      }
      if (!waitForPath(path, error)) {
        return false;
      }
    }

    return writeFile(path / "direction", "out", error);
  }

  bool preparePwm(std::string & error) const
  {
    if (!fs::exists(pwm_chip_)) {
      error = "PWM chip path does not exist: " + pwm_chip_;
      return false;
    }

    const auto path = pwmPath();
    if (!fs::exists(path)) {
      if (!writeFile(fs::path(pwm_chip_) / "export", std::to_string(pwm_channel_), error)) {
        return false;
      }
      if (!waitForPath(path, error)) {
        return false;
      }
    }

    return true;
  }

  fs::path gpioPath() const
  {
    return fs::path("/sys/class/gpio") / ("gpio" + std::to_string(gpio_pin_));
  }

  fs::path pwmPath() const
  {
    return fs::path(pwm_chip_) / ("pwm" + std::to_string(pwm_channel_));
  }

  bool waitForPath(const fs::path & path, std::string & error) const
  {
    for (int attempt = 0; attempt < 50; ++attempt) {
      if (fs::exists(path)) {
        return true;
      }
      std::this_thread::sleep_for(10ms);
    }

    error = "Timed out waiting for " + path.string();
    return false;
  }

  bool writeFile(const fs::path & path, const std::string & value, std::string & error) const
  {
    errno = 0;
    std::ofstream file(path);
    if (!file.is_open()) {
      error = "Failed to open " + path.string() + " for writing";
      if (errno != 0) {
        error += ": ";
        error += std::strerror(errno);
      }
      return false;
    }

    file << value;
    file.flush();
    file.close();
    if (!file) {
      error = "Failed to write '" + value + "' to " + path.string();
      if (errno != 0) {
        error += ": ";
        error += std::strerror(errno);
      }
      return false;
    }

    return true;
  }

  void sleepMs(int milliseconds) const
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(milliseconds));
  }

  void publishStatus()
  {
    std_msgs::msg::Bool status_msg;
    status_msg.data = electromagnet_enabled_;
    status_pub_->publish(status_msg);
  }

  rclcpp::Subscription<traj_utils::msg::ElectromagnetCmd>::SharedPtr cmd_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr status_pub_;

  int gpio_pin_;
  bool gpio_active_low_;
  std::string pwm_chip_;
  int pwm_channel_;
  double servo_min_angle_deg_;
  double servo_max_angle_deg_;
  int servo_min_pulse_ns_;
  int servo_max_pulse_ns_;
  int servo_period_ns_;
  double servo_home_angle_deg_;
  double servo_pick_angle_deg_;
  double servo_step_deg_;
  int servo_step_delay_ms_;
  int magnet_pick_action_delay_ms_;
  int magnet_place_action_delay_ms_;

  bool electromagnet_enabled_;
  double current_servo_angle_deg_{std::numeric_limits<double>::quiet_NaN()};
  bool pwm_configured_{false};

  std::mutex command_mutex_;
  std::condition_variable command_cv_;
  std::thread worker_thread_;
  bool pending_target_{false};
  bool has_pending_target_{false};
  bool worker_running_{false};
  bool shutting_down_{false};
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ElectromagnetControlNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
