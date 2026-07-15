#ifndef DRONE_CAMERA__CAMERA_STREAMER_HPP_
#define DRONE_CAMERA__CAMERA_STREAMER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <opencv2/opencv.hpp>

#include <memory>
#include <thread>
#include <atomic>

namespace drone_camera
{

class CameraStreamer : public rclcpp::Node
{
public:
  explicit CameraStreamer(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  ~CameraStreamer() override;

private:
  void captureLoop();
  bool onEnableService(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response);

  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr image_pub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_srv_;

  std::string camera_device_;
  int width_;
  int height_;
  double fps_;
  int jpeg_quality_;

  cv::VideoCapture cap_;
  std::atomic<bool> running_;
  std::atomic<bool> camera_active_;
  std::thread capture_thread_;
};

}  // namespace drone_camera

#endif  // DRONE_CAMERA__CAMERA_STREAMER_HPP_
