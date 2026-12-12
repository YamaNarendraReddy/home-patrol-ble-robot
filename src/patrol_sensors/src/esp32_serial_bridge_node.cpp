#include <array>
#include <chrono>
#include <cmath>
#include <fcntl.h>
#include <memory>
#include <string>
#include <termios.h>
#include <unistd.h>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/range.hpp>

#include "patrol_msgs/msg/fused_obstacle.hpp"
#include "patrol_msgs/msg/health_telemetry.hpp"
#include "patrol_sensors/esp32_protocol.hpp"

using namespace std::chrono_literals;

namespace patrol_sensors {

class Esp32SerialBridgeNode : public rclcpp::Node {
public:
  Esp32SerialBridgeNode() : Node("esp32_serial_bridge_node") {
    serial_port_ = declare_parameter<std::string>("serial_port", "/dev/ttyUSB0");
    baud_rate_ = declare_parameter<int>("baud_rate", 115200);

    us_pub_ = create_publisher<sensor_msgs::msg::Range>("/ultrasonic/range", 10);
    scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("/tof/scan", 10);

    obs_sub_ = create_subscription<patrol_msgs::msg::FusedObstacle>(
        "/patrol/obstacle", 10,
        [this](const patrol_msgs::msg::FusedObstacle::SharedPtr msg) {
          obs_estop_ = msg->emergency_stop;
          send_buzzer_state();
        });

    health_sub_ = create_subscription<patrol_msgs::msg::HealthTelemetry>(
        "/health/telemetry", 10,
        [this](const patrol_msgs::msg::HealthTelemetry::SharedPtr msg) {
          health_alert_ = msg->alert_triggered;
          send_buzzer_state();
        });

    sweep_ranges_.fill(4.0F);
    open_serial();

    timer_ = create_wall_timer(10ms, std::bind(&Esp32SerialBridgeNode::poll_serial, this));
  }

  ~Esp32SerialBridgeNode() override {
    if (fd_ >= 0) {
      ::close(fd_);
    }
  }

private:
  void open_serial() {
    last_open_try_s_ = now().seconds();
    fd_ = ::open(serial_port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      RCLCPP_WARN(get_logger(), "Could not open ESP32 port %s (waiting...)",
                  serial_port_.c_str());
      return;
    }

    termios tty{};
    if (::tcgetattr(fd_, &tty) == 0) {
      cfmakeraw(&tty);
      const speed_t spd = (baud_rate_ == 115200) ? B115200 : B9600;
      cfsetispeed(&tty, spd);
      cfsetospeed(&tty, spd);
      tty.c_cflag |= (CLOCAL | CREAD);
      ::tcsetattr(fd_, TCSANOW, &tty);
    }
    RCLCPP_INFO(get_logger(), "Connected to ESP32 on %s @ %d baud",
                serial_port_.c_str(), baud_rate_);
  }

  void send_buzzer_state() {
    if (fd_ < 0) {
      return;
    }
    const bool want = obs_estop_ || health_alert_;
    if (want == last_buzzer_) {
      return;
    }
    last_buzzer_ = want;
    const auto cmd = format_esp32_buzzer_cmd(want);
    (void)::write(fd_, cmd.data(), cmd.size());
  }

  void poll_serial() {
    if (fd_ < 0) {
      // Retry (1 Hz) so a late/hot-plugged ESP32 connects without restart.
      const double t_s = now().seconds();
      if (t_s - last_open_try_s_ >= 1.0) {
        last_open_try_s_ = t_s;
        open_serial();
      }
      return;
    }
    char buf[128];
    const ssize_t n = ::read(fd_, buf, sizeof(buf));
    if (n <= 0) {
      return;
    }
    for (ssize_t i = 0; i < n; ++i) {
      if (buf[i] == '\n' || buf[i] == '\r') {
        if (!rx_line_.empty()) {
          handle_line(rx_line_);
          rx_line_.clear();
        }
      } else if (rx_line_.size() < 96) {
        rx_line_.push_back(buf[i]);
      }
    }
  }

  void handle_line(const std::string& line) {
    Esp32UltrasonicSample sample;
    if (!parse_esp32_ultrasonic_line(line, sample)) {
      return;
    }

    const auto stamp = now();
    if (std::abs(sample.angle_deg) <= 15) {
      sensor_msgs::msg::Range range;
      range.header.stamp = stamp;
      range.header.frame_id = "ultrasonic_link";
      range.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
      range.field_of_view = 0.52F;
      range.min_range = 0.02F;
      range.max_range = 4.00F;
      range.range = sample.range_m;
      us_pub_->publish(range);
    }

    // Populate 7-sector scan (-45..+45 deg, 15 deg step) from servo sweep
    const int idx = std::clamp((sample.angle_deg + 45) / 15, 0, 6);
    sweep_ranges_[static_cast<size_t>(idx)] = sample.range_m;

    sensor_msgs::msg::LaserScan scan;
    scan.header.stamp = stamp;
    scan.header.frame_id = "tof_link";
    scan.angle_min = -0.785398F;
    scan.angle_max = 0.785398F;
    scan.angle_increment = 0.261799F;  // 15 deg
    scan.range_min = 0.02F;
    scan.range_max = 4.00F;
    scan.ranges.assign(sweep_ranges_.begin(), sweep_ranges_.end());
    scan_pub_->publish(scan);
  }

  std::string serial_port_;
  int baud_rate_ = 115200;
  int fd_ = -1;
  double last_open_try_s_ = -1e9;
  std::string rx_line_;
  std::array<float, 7> sweep_ranges_{};
  bool obs_estop_ = false;
  bool health_alert_ = false;
  bool last_buzzer_ = false;

  rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr us_pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Subscription<patrol_msgs::msg::FusedObstacle>::SharedPtr obs_sub_;
  rclcpp::Subscription<patrol_msgs::msg::HealthTelemetry>::SharedPtr health_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace patrol_sensors

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<patrol_sensors::Esp32SerialBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
