#include <chrono>
#include <limits>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "patrol_msgs/msg/fused_obstacle.hpp"
#include "patrol_sensors/sensor_fusion.hpp"

using namespace std::chrono_literals;

namespace patrol_sensors {

class TofUltrasonicFusionNode : public rclcpp::Node {
public:
  TofUltrasonicFusionNode()
      : Node("tof_ultrasonic_fusion_node"),
        tf_buffer_(this->get_clock()),
        tf_listener_(tf_buffer_) {
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    cfg_.obstacle_threshold_m =
        static_cast<float>(declare_parameter<double>("obstacle_threshold_m", 0.65));
    cfg_.emergency_stop_threshold_m =
        static_cast<float>(declare_parameter<double>("emergency_stop_threshold_m", 0.25));
    cfg_.ultrasonic_fov_rad =
        static_cast<float>(declare_parameter<double>("ultrasonic_fov_rad", 0.52));

    us_sub_ = create_subscription<sensor_msgs::msg::Range>(
        "/ultrasonic/range", 10,
        std::bind(&TofUltrasonicFusionNode::on_ultrasonic, this, std::placeholders::_1));

    tof_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/tof/scan", 10,
        std::bind(&TofUltrasonicFusionNode::on_tof, this, std::placeholders::_1));

    obstacle_pub_ = create_publisher<patrol_msgs::msg::FusedObstacle>("/patrol/obstacle", 10);
    fused_scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("/patrol/fused_scan", 10);

    timer_ = create_wall_timer(50ms, std::bind(&TofUltrasonicFusionNode::publish_fusion, this));
    RCLCPP_INFO(get_logger(), "ToF + Ultrasonic fusion node initialized (base=%s)",
                base_frame_.c_str());
  }

private:
  void on_ultrasonic(const sensor_msgs::msg::Range::SharedPtr msg) {
    last_us_ = *msg;
    has_us_ = true;
    last_us_s_ = now().seconds();
    lookup_sensor_offset(msg->header.frame_id, cfg_.ultrasonic_offset_x_m);
  }

  void on_tof(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    last_tof_ = *msg;
    has_tof_ = true;
    last_tof_s_ = now().seconds();
    lookup_sensor_offset(msg->header.frame_id, cfg_.tof_offset_x_m);
  }

  void lookup_sensor_offset(const std::string& sensor_frame, float& offset_x_out) {
    if (sensor_frame.empty() || sensor_frame == base_frame_) {
      return;
    }
    try {
      const auto tf = tf_buffer_.lookupTransform(
          base_frame_, sensor_frame, tf2::TimePointZero);
      offset_x_out = static_cast<float>(tf.transform.translation.x);
    } catch (const tf2::TransformException&) {
      // Keep configured default offset until static TF2 publisher is ready
    }
  }

  void publish_fusion() {
    // Fail-safe: sensor data older than kStaleAfterS is treated as absent.
    // Without this, a dead publisher would freeze the last (possibly
    // "all clear") ranges forever and the robot would drive blind.
    const double t_now_s = now().seconds();
    const bool us_fresh = has_us_ && (t_now_s - last_us_s_ <= kStaleAfterS);
    const bool tof_fresh = has_tof_ && (t_now_s - last_tof_s_ <= kStaleAfterS);
    if (!us_fresh && !tof_fresh) {
      return;  // controller's own staleness guard then forces EMERGENCY_STOP
    }

    const float us_range =
        us_fresh ? last_us_.range : std::numeric_limits<float>::infinity();
    const float us_min = us_fresh ? last_us_.min_range : 0.02F;
    const float us_max = us_fresh ? last_us_.max_range : 4.0F;

    const std::vector<float> empty_ranges;
    const auto& tof_ranges = tof_fresh ? last_tof_.ranges : empty_ranges;
    const float angle_min = tof_fresh ? last_tof_.angle_min : -0.785F;
    const float angle_inc = tof_fresh ? last_tof_.angle_increment : 0.05F;
    const float tof_min = tof_fresh ? last_tof_.range_min : 0.03F;
    const float tof_max = tof_fresh ? last_tof_.range_max : 4.0F;

    const auto fused = fuse_ultrasonic_and_tof(
        us_range, us_min, us_max,
        tof_ranges, angle_min, angle_inc, tof_min, tof_max, cfg_);

    patrol_msgs::msg::FusedObstacle obs;
    obs.header.stamp = now();
    obs.header.frame_id = base_frame_;
    obs.min_range_m = fused.min_range_m;
    obs.ultrasonic_range_m = fused.ultrasonic_range_m;
    obs.tof_min_range_m = fused.tof_min_range_m;
    obs.bearing_rad = fused.bearing_rad;
    obs.obstacle_detected = fused.obstacle_detected;
    obs.emergency_stop = fused.emergency_stop;
    obs.source_mask = fused.source_mask;
    obstacle_pub_->publish(obs);

    if (tof_fresh) {
      auto scan = last_tof_;
      scan.header.stamp = obs.header.stamp;
      scan.header.frame_id = base_frame_;
      scan.ranges = fused.fused_ranges;
      fused_scan_pub_->publish(scan);
    }
  }

  std::string base_frame_;
  FusionConfig cfg_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  sensor_msgs::msg::Range last_us_;
  sensor_msgs::msg::LaserScan last_tof_;
  bool has_us_ = false;
  bool has_tof_ = false;
  double last_us_s_ = -1e9;
  double last_tof_s_ = -1e9;
  static constexpr double kStaleAfterS = 0.5;

  rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr us_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr tof_sub_;
  rclcpp::Publisher<patrol_msgs::msg::FusedObstacle>::SharedPtr obstacle_pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr fused_scan_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace patrol_sensors

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<patrol_sensors::TofUltrasonicFusionNode>());
  rclcpp::shutdown();
  return 0;
}
