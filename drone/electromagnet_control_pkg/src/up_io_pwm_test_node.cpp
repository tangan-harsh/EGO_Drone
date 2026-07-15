#include <cerrno>
#include <chrono>
#include <cstring>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "electromagnet_control_pkg/srv/set_io_level.hpp"
#include "electromagnet_control_pkg/srv/set_servo_angle.hpp"

namespace fs = std::filesystem;
using namespace std::chrono_literals;

class UpIoPwmTestNode : public rclcpp::Node
{
public:
  UpIoPwmTestNode() : Node("up_io_pwm_test_node")
  {
    allowed_gpio_pins_ = declare_parameter<std::vector<int64_t>>("allowed_gpio_pins", {9});
    pwm_chip_ = declare_parameter<std::string>("pwm_chip", "/sys/class/pwm/pwmchip0");
    pwm_channel_ = declare_parameter<int>("pwm_channel", 1);
    servo_min_angle_deg_ = declare_parameter<double>("servo_min_angle_deg", 0.0);
    servo_max_angle_deg_ = declare_parameter<double>("servo_max_angle_deg", 180.0);
    servo_min_pulse_ns_ = declare_parameter<int>("servo_min_pulse_ns", 500000);
    servo_max_pulse_ns_ = declare_parameter<int>("servo_max_pulse_ns", 2500000);
    servo_period_ns_ = declare_parameter<int>("servo_period_ns", 20000000);

    set_io_service_ = create_service<electromagnet_control_pkg::srv::SetIoLevel>(
        "set_io_level",
        std::bind(&UpIoPwmTestNode::setIoLevel, this, std::placeholders::_1, std::placeholders::_2));

    set_servo_service_ = create_service<electromagnet_control_pkg::srv::SetServoAngle>(
        "set_servo_angle",
        std::bind(&UpIoPwmTestNode::setServoAngle, this, std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(get_logger(), "UP IO/PWM test node ready");
    RCLCPP_INFO(get_logger(), "GPIO service: set_io_level (allowed: 9, active low)");
    RCLCPP_INFO(get_logger(), "PWM service:  set_servo_angle (%s/pwm%d)",
                pwm_chip_.c_str(), pwm_channel_);
  }

  ~UpIoPwmTestNode() override
  {
    const auto pwm_path = pwmPath();
    if (fs::exists(pwm_path / "enable")) {
      std::string error;
      if (!writeFile(pwm_path / "enable", "0", error)) {
        RCLCPP_WARN(get_logger(), "Failed to disable PWM on shutdown: %s", error.c_str());
      }
    }
  }

private:
  void setIoLevel(
      const std::shared_ptr<electromagnet_control_pkg::srv::SetIoLevel::Request> request,
      std::shared_ptr<electromagnet_control_pkg::srv::SetIoLevel::Response> response)
  {
    const int gpio = static_cast<int>(request->io);
    if (!isAllowedGpio(gpio)) {
      response->success = false;
      response->message = "Only Linux GPIO 9 is allowed";
      return;
    }

    std::string error;
    if (!prepareGpio(gpio, error)) {
      response->success = false;
      response->message = error;
      return;
    }

    const auto gpio_path = gpioPath(gpio);
    const bool physical_high = !request->level;
    if (!writeFile(gpio_path / "value", physical_high ? "1" : "0", error)) {
      response->success = false;
      response->message = error;
      return;
    }

    response->success = true;
    response->message = "GPIO " + std::to_string(gpio) +
                        (request->level ? " active (physical low)" : " inactive (physical high)");
    RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
  }

  void setServoAngle(
      const std::shared_ptr<electromagnet_control_pkg::srv::SetServoAngle::Request> request,
      std::shared_ptr<electromagnet_control_pkg::srv::SetServoAngle::Response> response)
  {
    if (!std::isfinite(request->angle_deg) ||
        request->angle_deg < servo_min_angle_deg_ ||
        request->angle_deg > servo_max_angle_deg_) {
      std::ostringstream oss;
      oss << "angle_deg must be in [" << servo_min_angle_deg_ << ", "
          << servo_max_angle_deg_ << "]";
      response->success = false;
      response->message = oss.str();
      return;
    }

    std::string error;
    if (!preparePwm(error)) {
      response->success = false;
      response->message = error;
      return;
    }

    const double span = servo_max_angle_deg_ - servo_min_angle_deg_;
    const double ratio = span == 0.0 ? 0.0 : (request->angle_deg - servo_min_angle_deg_) / span;
    const auto duty_ns = static_cast<int>(
        std::llround(servo_min_pulse_ns_ + ratio * (servo_max_pulse_ns_ - servo_min_pulse_ns_)));

    const auto pwm_path = pwmPath();
    if (!writeFile(pwm_path / "period", std::to_string(servo_period_ns_), error) ||
        !writeFile(pwm_path / "duty_cycle", std::to_string(duty_ns), error) ||
        !writeFile(pwm_path / "enable", "1", error)) {
      response->success = false;
      response->message = error;
      return;
    }

    std::ostringstream oss;
    oss << "Servo angle set to " << request->angle_deg << " deg"
        << " (duty " << duty_ns << " ns)";
    response->success = true;
    response->message = oss.str();
    RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
  }

  bool isAllowedGpio(int gpio) const
  {
    for (const auto allowed : allowed_gpio_pins_) {
      if (gpio == allowed) {
        return true;
      }
    }
    return false;
  }

  bool prepareGpio(int gpio, std::string & error) const
  {
    const auto path = gpioPath(gpio);
    if (!fs::exists(path)) {
      if (!writeFile("/sys/class/gpio/export", std::to_string(gpio), error)) {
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

  fs::path gpioPath(int gpio) const
  {
    return fs::path("/sys/class/gpio") / ("gpio" + std::to_string(gpio));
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
    if (!file.good()) {
      error = "Failed to write '" + value + "' to " + path.string();
      if (errno != 0) {
        error += ": ";
        error += std::strerror(errno);
      }
      return false;
    }

    return true;
  }

  std::vector<int64_t> allowed_gpio_pins_;
  std::string pwm_chip_;
  int pwm_channel_;
  double servo_min_angle_deg_;
  double servo_max_angle_deg_;
  int servo_min_pulse_ns_;
  int servo_max_pulse_ns_;
  int servo_period_ns_;

  rclcpp::Service<electromagnet_control_pkg::srv::SetIoLevel>::SharedPtr set_io_service_;
  rclcpp::Service<electromagnet_control_pkg::srv::SetServoAngle>::SharedPtr set_servo_service_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<UpIoPwmTestNode>());
  rclcpp::shutdown();
  return 0;
}
