#include <chrono>
#include <memory>
#include <string>

#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/image_transport.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "patrol_vision/v4l2_capture.hpp"

using namespace std::chrono_literals;

namespace patrol_vision {

class V4L2CameraNode : public rclcpp::Node {
public:
  V4L2CameraNode() : Node("v4l2_camera_node") {
    device_path_ = declare_parameter<std::string>("device_path", "/dev/video0");
    frame_id_ = declare_parameter<std::string>("frame_id", "camera_link");
    width_ = static_cast<uint32_t>(declare_parameter<int>("width", 640));
    height_ = static_cast<uint32_t>(declare_parameter<int>("height", 480));
    fps_ = static_cast<uint32_t>(declare_parameter<int>("fps", 15));
    simulation_mode_ = declare_parameter<bool>("simulation_mode", true);
    const auto pix_fmt = declare_parameter<std::string>("pixel_format", "YUYV");

    config_.device_path = device_path_;
    config_.width = width_;
    config_.height = height_;
    config_.fps = fps_;
    config_.format = (pix_fmt == "MJPEG") ? PixelFormat::MJPEG : PixelFormat::YUYV;

    image_pub_ = create_publisher<sensor_msgs::msg::Image>("/camera/image_raw", 10);
    info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>("/camera/camera_info", 10);

    if (!simulation_mode_) {
      std::string err;
      if (!capture_.open(config_, err)) {
        RCLCPP_WARN(get_logger(),
                    "V4L2 open failed (%s); falling back to synthetic feed",
                    err.c_str());
        simulation_mode_ = true;
      } else {
        RCLCPP_INFO(get_logger(), "Opened V4L2 device %s (%ux%u @ %ufps)",
                    device_path_.c_str(), width_, height_, fps_);
      }
    } else {
      RCLCPP_INFO(get_logger(), "V4L2 camera node running in simulation mode (%ux%u @ %ufps)",
                  width_, height_, fps_);
    }

    const auto period = std::chrono::milliseconds(1000 / (fps_ > 0 ? fps_ : 15));
    timer_ = create_wall_timer(period, std::bind(&V4L2CameraNode::on_timer, this));
  }

private:
  void on_timer() {
    cv::Mat bgr;
    if (simulation_mode_) {
      bgr = V4L2Capture::generate_synthetic_frame(
          width_, height_, seq_, "PATROL V4L2 [SIM]");
    } else {
      std::string err;
      if (!capture_.grab_frame(bgr, 200, err)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "V4L2 grab failed: %s", err.c_str());
        return;
      }
    }

    const auto stamp = now();
    std_msgs::msg::Header header;
    header.stamp = stamp;
    header.frame_id = frame_id_;

    auto img_msg = cv_bridge::CvImage(header, "bgr8", bgr).toImageMsg();
    image_pub_->publish(*img_msg);

    sensor_msgs::msg::CameraInfo info;
    info.header = header;
    info.width = static_cast<uint32_t>(bgr.cols);
    info.height = static_cast<uint32_t>(bgr.rows);
    info.distortion_model = "plumb_bob";
    info.d = {0.0, 0.0, 0.0, 0.0, 0.0};
    const double fx = static_cast<double>(info.width);
    const double fy = static_cast<double>(info.width);
    const double cx = static_cast<double>(info.width) * 0.5;
    const double cy = static_cast<double>(info.height) * 0.5;
    info.k = {fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0};
    info.p = {fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0};
    info_pub_->publish(info);

    ++seq_;
  }

  std::string device_path_;
  std::string frame_id_;
  uint32_t width_ = 640;
  uint32_t height_ = 480;
  uint32_t fps_ = 15;
  bool simulation_mode_ = true;
  uint64_t seq_ = 0;

  V4L2Config config_;
  V4L2Capture capture_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace patrol_vision

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<patrol_vision::V4L2CameraNode>());
  rclcpp::shutdown();
  return 0;
}
