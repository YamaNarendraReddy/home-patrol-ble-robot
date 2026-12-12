#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

using namespace std::chrono_literals;

namespace patrol_sensors {

namespace {

struct CircleObstacle {
  double x;
  double y;
  double radius;
};

double ray_circle_intersect(double ox, double oy, double dx, double dy,
                            const CircleObstacle& c, double max_range) {
  const double fx = ox - c.x;
  const double fy = oy - c.y;
  const double b = 2.0 * (fx * dx + fy * dy);
  const double q = fx * fx + fy * fy - c.radius * c.radius;
  const double disc = b * b - 4.0 * q;
  if (disc < 0.0) {
    return max_range;
  }
  const double t = (-b - std::sqrt(disc)) * 0.5;
  if (t > 0.02 && t < max_range) {
    return t;
  }
  return max_range;
}

double raycast_room(double ox, double oy, double theta, double max_range,
                    const std::vector<CircleObstacle>& obstacles) {
  const double dx = std::cos(theta);
  const double dy = std::sin(theta);
  double best = max_range;

  // Domestic room bounds: x in [-1.5, 5.5], y in [-1.5, 4.5]
  constexpr double kMinX = -1.5;
  constexpr double kMaxX = 5.5;
  constexpr double kMinY = -1.5;
  constexpr double kMaxY = 4.5;

  if (std::fabs(dx) > 1e-6) {
    const double tx1 = (kMinX - ox) / dx;
    const double tx2 = (kMaxX - ox) / dx;
    if (tx1 > 0.02) best = std::min(best, tx1);
    if (tx2 > 0.02) best = std::min(best, tx2);
  }
  if (std::fabs(dy) > 1e-6) {
    const double ty1 = (kMinY - oy) / dy;
    const double ty2 = (kMaxY - oy) / dy;
    if (ty1 > 0.02) best = std::min(best, ty1);
    if (ty2 > 0.02) best = std::min(best, ty2);
  }

  for (const auto& obs : obstacles) {
    best = std::min(best, ray_circle_intersect(ox, oy, dx, dy, obs, max_range));
  }
  return best;
}

}  // namespace

/**
 * @brief SIL simulator for VL53L5CX ToF LiDAR + HC-SR04 Ultrasonic in a room.
 */
class DomesticSensorSimNode : public rclcpp::Node {
public:
  DomesticSensorSimNode()
      : Node("domestic_sensor_sim_node"),
        tf_buffer_(this->get_clock()),
        tf_listener_(tf_buffer_) {
    tof_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("/tof/scan", 10);
    us_pub_ = create_publisher<sensor_msgs::msg::Range>("/ultrasonic/range", 10);

    // Domestic furniture obstacles (coffee table, sofa corner, dining chair)
    obstacles_ = {
        {1.8, 0.35, 0.30},
        {3.2, 1.80, 0.35},
        {1.2, 2.50, 0.28},
    };

    timer_ = create_wall_timer(50ms, std::bind(&DomesticSensorSimNode::on_timer, this));
    RCLCPP_INFO(get_logger(), "Domestic sensor SIL simulator started");
  }

private:
  void on_timer() {
    double rx = 0.0;
    double ry = 0.0;
    double ryaw = 0.0;

    try {
      const auto tf = tf_buffer_.lookupTransform("odom", "base_link", tf2::TimePointZero);
      rx = tf.transform.translation.x;
      ry = tf.transform.translation.y;
      ryaw = tf2::getYaw(tf.transform.rotation);
    } catch (const tf2::TransformException&) {
      // Fallback to origin before first odom broadcast
    }

    const auto stamp = now();
    constexpr float kAngleMin = -0.785398F;  // -45 deg
    constexpr float kAngleMax = 0.785398F;   // +45 deg
    constexpr int kBeams = 33;
    constexpr float kMaxRange = 4.0F;

    sensor_msgs::msg::LaserScan scan;
    scan.header.stamp = stamp;
    scan.header.frame_id = "tof_link";
    scan.angle_min = kAngleMin;
    scan.angle_max = kAngleMax;
    scan.angle_increment = (kAngleMax - kAngleMin) / static_cast<float>(kBeams - 1);
    scan.range_min = 0.03F;
    scan.range_max = kMaxRange;
    scan.ranges.resize(kBeams);

    const double tof_ox = rx + 0.10 * std::cos(ryaw);
    const double tof_oy = ry + 0.10 * std::sin(ryaw);
    for (int i = 0; i < kBeams; ++i) {
      const double a = ryaw + kAngleMin + i * scan.angle_increment;
      scan.ranges[i] = static_cast<float>(
          raycast_room(tof_ox, tof_oy, a, kMaxRange, obstacles_));
    }
    tof_pub_->publish(scan);

    // Wide-cone ultrasonic (~30 deg) takes minimum across 5 sub-rays
    const double us_ox = rx + 0.12 * std::cos(ryaw);
    const double us_oy = ry + 0.12 * std::sin(ryaw);
    double us_min = kMaxRange;
    for (int k = -2; k <= 2; ++k) {
      const double a = ryaw + k * 0.13;
      us_min = std::min(us_min, raycast_room(us_ox, us_oy, a, kMaxRange, obstacles_));
    }

    sensor_msgs::msg::Range range;
    range.header.stamp = stamp;
    range.header.frame_id = "ultrasonic_link";
    range.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
    range.field_of_view = 0.52F;
    range.min_range = 0.02F;
    range.max_range = kMaxRange;
    range.range = static_cast<float>(us_min);
    us_pub_->publish(range);
  }

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::vector<CircleObstacle> obstacles_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr tof_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr us_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace patrol_sensors

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<patrol_sensors::DomesticSensorSimNode>());
  rclcpp::shutdown();
  return 0;
}
