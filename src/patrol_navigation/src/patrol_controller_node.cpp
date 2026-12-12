#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "patrol_msgs/msg/fused_obstacle.hpp"
#include "patrol_msgs/msg/health_telemetry.hpp"
#include "patrol_msgs/msg/patrol_status.hpp"
#include "patrol_navigation/patrol_planner.hpp"

using namespace std::chrono_literals;

namespace patrol_navigation {

class PatrolControllerNode : public rclcpp::Node {
public:
  PatrolControllerNode()
      : Node("patrol_controller_node"),
        tf_broadcaster_(this),
        planner_({{1.5, 0.0}, {2.8, 1.2}, {1.6, 2.8}, {0.0, 1.5}, {0.0, 0.0}}) {
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");

    PlannerConfig cfg;
    cfg.max_linear_speed = declare_parameter<double>("max_linear_speed", 0.35);
    cfg.max_angular_speed = declare_parameter<double>("max_angular_speed", 1.1);
    cfg.waypoint_tolerance_m = declare_parameter<double>("waypoint_tolerance_m", 0.20);

    const auto wp_flat = declare_parameter<std::vector<double>>(
        "waypoints_xy", {1.5, 0.0, 2.8, 1.2, 1.6, 2.8, 0.0, 1.5, 0.0, 0.0});
    std::vector<Waypoint> wps;
    for (size_t i = 0; i + 1 < wp_flat.size(); i += 2) {
      wps.push_back({wp_flat[i], wp_flat[i + 1]});
    }
    if (!wps.empty()) {
      planner_ = PatrolPlanner(std::move(wps), cfg);
    }

    obs_sub_ = create_subscription<patrol_msgs::msg::FusedObstacle>(
        "/patrol/obstacle", 10,
        [this](const patrol_msgs::msg::FusedObstacle::SharedPtr msg) {
          last_obs_ = *msg;
          has_obs_ = true;
          last_obs_s_ = now().seconds();
        });

    health_sub_ = create_subscription<patrol_msgs::msg::HealthTelemetry>(
        "/health/telemetry", 10,
        [this](const patrol_msgs::msg::HealthTelemetry::SharedPtr msg) {
          health_alert_ = msg->alert_triggered;
        });

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    status_pub_ = create_publisher<patrol_msgs::msg::PatrolStatus>("/patrol/status", 10);

    last_step_ = now();
    timer_ = create_wall_timer(50ms, std::bind(&PatrolControllerNode::on_timer, this));
    RCLCPP_INFO(get_logger(), "Patrol controller started (%zu waypoints, TF2 %s -> %s)",
                planner_.total_waypoints(), odom_frame_.c_str(), base_frame_.c_str());
  }

private:
  void on_timer() {
    const auto t_now = now();
    const double dt = std::clamp((t_now - last_step_).seconds(), 0.001, 0.2);
    last_step_ = t_now;

    // Fail-safe: missing/stale obstacle data forces EMERGENCY_STOP rather
    // than trusting a frozen "all clear" from a dead fusion node.
    const bool obs_stale = !has_obs_ || (t_now.seconds() - last_obs_s_ > 0.5);
    if (obs_stale) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "No fresh /patrol/obstacle; forcing EMERGENCY_STOP");
    }
    const bool obstacle_detected =
        !obs_stale && has_obs_ ? last_obs_.obstacle_detected : false;
    const bool emergency_stop = obs_stale || (has_obs_ && last_obs_.emergency_stop);
    const float bearing = has_obs_ ? last_obs_.bearing_rad : 0.0F;

    const auto cmd = planner_.step(
        pose_, obstacle_detected, emergency_stop, bearing, health_alert_);

    // Integrate differential-drive kinematics for TF2 spatial tracking
    const double ds = cmd.linear_x * dt;
    pose_.x += ds * std::cos(pose_.yaw);
    pose_.y += ds * std::sin(pose_.yaw);
    pose_.yaw += cmd.angular_z * dt;
    distance_traveled_m_ += static_cast<float>(std::fabs(ds));

    geometry_msgs::msg::Twist twist;
    twist.linear.x = cmd.linear_x;
    twist.angular.z = cmd.angular_z;
    cmd_pub_->publish(twist);

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, pose_.yaw);
    const auto q_msg = tf2::toMsg(q);

    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = t_now;
    tf_msg.header.frame_id = odom_frame_;
    tf_msg.child_frame_id = base_frame_;
    tf_msg.transform.translation.x = pose_.x;
    tf_msg.transform.translation.y = pose_.y;
    tf_msg.transform.translation.z = 0.0;
    tf_msg.transform.rotation = q_msg;
    tf_broadcaster_.sendTransform(tf_msg);

    nav_msgs::msg::Odometry odom;
    odom.header = tf_msg.header;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = pose_.x;
    odom.pose.pose.position.y = pose_.y;
    odom.pose.pose.orientation = q_msg;
    odom.twist.twist = twist;
    odom_pub_->publish(odom);

    patrol_msgs::msg::PatrolStatus status;
    status.header.stamp = t_now;
    status.header.frame_id = base_frame_;
    status.state = cmd.state;
    status.current_waypoint_idx = static_cast<uint32_t>(planner_.current_waypoint_idx());
    status.total_waypoints = static_cast<uint32_t>(planner_.total_waypoints());
    status.distance_traveled_m = distance_traveled_m_;
    status_pub_->publish(status);
  }

  std::string odom_frame_;
  std::string base_frame_;
  tf2_ros::TransformBroadcaster tf_broadcaster_;
  PatrolPlanner planner_;
  Pose2D pose_;
  float distance_traveled_m_ = 0.0F;
  rclcpp::Time last_step_;

  patrol_msgs::msg::FusedObstacle last_obs_;
  bool has_obs_ = false;
  double last_obs_s_ = -1e9;
  bool health_alert_ = false;

  rclcpp::Subscription<patrol_msgs::msg::FusedObstacle>::SharedPtr obs_sub_;
  rclcpp::Subscription<patrol_msgs::msg::HealthTelemetry>::SharedPtr health_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<patrol_msgs::msg::PatrolStatus>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace patrol_navigation

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<patrol_navigation::PatrolControllerNode>());
  rclcpp::shutdown();
  return 0;
}
