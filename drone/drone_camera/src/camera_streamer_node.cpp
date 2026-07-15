#include "drone_camera/camera_streamer.hpp"

#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include <chrono>

namespace drone_camera
{

CameraStreamer::CameraStreamer(const rclcpp::NodeOptions &options)
: Node("camera_streamer", options),
  running_(false),
  camera_active_(false)
{
  declare_parameter("camera_device", "/dev/video0");
  declare_parameter("width", 640);
  declare_parameter("height", 480);
  declare_parameter("fps", 10.0);
  declare_parameter("jpeg_quality", 60);

  get_parameter("camera_device", camera_device_);
  get_parameter("width", width_);
  get_parameter("height", height_);
  get_parameter("fps", fps_);
  get_parameter("jpeg_quality", jpeg_quality_);

  image_pub_ = create_publisher<sensor_msgs::msg::CompressedImage>(
    "camera/image_raw/compressed", rclcpp::QoS(1).best_effort());

  enable_srv_ = create_service<std_srvs::srv::SetBool>(
    "camera/enable",
    std::bind(&CameraStreamer::onEnableService, this,
              std::placeholders::_1, std::placeholders::_2));

  RCLCPP_INFO(get_logger(),
    "CameraStreamer initialized. device=%s, %dx%d, %.1f fps, quality=%d",
    camera_device_.c_str(), width_, height_, fps_, jpeg_quality_);
  RCLCPP_INFO(get_logger(), "Camera starts disabled. Call camera/enable(true) to start streaming.");
}

CameraStreamer::~CameraStreamer()
{
  running_ = false;
  if (capture_thread_.joinable()) {
    capture_thread_.join();
  }
  if (cap_.isOpened()) {
    cap_.release();
  }
}

bool CameraStreamer::onEnableService(
  const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
  std::shared_ptr<std_srvs::srv::SetBool::Response> response)
{
  if (request->data) {
    if (camera_active_) {
      response->success = true;
      response->message = "Camera already active";
      return true;
    }

    if (!cap_.open(camera_device_, cv::CAP_V4L2)) {
      response->success = false;
      response->message = "Failed to open camera device: " + camera_device_;
      RCLCPP_ERROR(get_logger(), "%s", response->message.c_str());
      return true;
    }

    cap_.set(cv::CAP_PROP_BUFFERSIZE, 1);
    cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
    cap_.set(cv::CAP_PROP_FRAME_WIDTH, width_);
    cap_.set(cv::CAP_PROP_FRAME_HEIGHT, height_);
    cap_.set(cv::CAP_PROP_FPS, fps_);

    camera_active_ = true;
    running_ = true;
    capture_thread_ = std::thread(&CameraStreamer::captureLoop, this);

    response->success = true;
    response->message = "Camera started";
    RCLCPP_INFO(get_logger(), "Camera streaming started.");
  } else {
    camera_active_ = false;
    running_ = false;
    if (capture_thread_.joinable()) {
      capture_thread_.join();
    }
    if (cap_.isOpened()) {
      cap_.release();
    }
    response->success = true;
    response->message = "Camera stopped";
    RCLCPP_INFO(get_logger(), "Camera streaming stopped.");
  }

  return true;
}

void CameraStreamer::captureLoop()
{
  cv::Mat frame;
  std::vector<uchar> jpeg_buf;
  std::vector<int> params = {cv::IMWRITE_JPEG_QUALITY, jpeg_quality_};

  rclcpp::Rate rate(fps_);
  auto stats_start = std::chrono::steady_clock::now();
  auto last_stats = stats_start;
  size_t published_frames = 0;
  size_t total_jpeg_bytes = 0;
  double total_capture_ms = 0.0;
  double total_encode_ms = 0.0;

  while (running_ && rclcpp::ok()) {
    const auto capture_start = std::chrono::steady_clock::now();
    if (!cap_.read(frame) || frame.empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Camera read failed or empty frame");
      rate.sleep();
      continue;
    }
    const auto capture_end = std::chrono::steady_clock::now();

    jpeg_buf.clear();
    const auto encode_start = std::chrono::steady_clock::now();
    const bool encoded = cv::imencode(".jpg", frame, jpeg_buf, params);
    const auto encode_end = std::chrono::steady_clock::now();
    if (!encoded || jpeg_buf.empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "JPEG encode failed or empty output");
      rate.sleep();
      continue;
    }
    const auto jpeg_size = jpeg_buf.size();

    auto msg = std::make_unique<sensor_msgs::msg::CompressedImage>();
    msg->header.stamp = now();
    msg->header.frame_id = "camera";
    msg->format = "jpeg";
    msg->data = std::move(jpeg_buf);

    image_pub_->publish(std::move(msg));

    ++published_frames;
    total_jpeg_bytes += jpeg_size;
    total_capture_ms += std::chrono::duration<double, std::milli>(capture_end - capture_start).count();
    total_encode_ms += std::chrono::duration<double, std::milli>(encode_end - encode_start).count();

    const auto now_steady = std::chrono::steady_clock::now();
    const auto stats_elapsed = std::chrono::duration<double>(now_steady - last_stats).count();
    if (stats_elapsed >= 5.0 && published_frames > 0) {
      const double avg_kb = static_cast<double>(total_jpeg_bytes) / published_frames / 1024.0;
      const double avg_capture_ms = total_capture_ms / published_frames;
      const double avg_encode_ms = total_encode_ms / published_frames;
      const double actual_fps = static_cast<double>(published_frames) /
        std::chrono::duration<double>(now_steady - stats_start).count();
      RCLCPP_INFO(get_logger(),
        "Camera stats: fps=%.1f avg_jpeg=%.1fKB capture=%.1fms encode=%.1fms",
        actual_fps, avg_kb, avg_capture_ms, avg_encode_ms);

      stats_start = now_steady;
      last_stats = now_steady;
      published_frames = 0;
      total_jpeg_bytes = 0;
      total_capture_ms = 0.0;
      total_encode_ms = 0.0;
    }

    rate.sleep();
  }

  RCLCPP_INFO(get_logger(), "Capture loop exited.");
}

}  // namespace drone_camera

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<drone_camera::CameraStreamer>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
