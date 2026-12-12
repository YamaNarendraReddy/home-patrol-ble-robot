#include "patrol_navigation/patrol_planner.hpp"

#include <algorithm>
#include <cmath>

namespace patrol_navigation {

namespace {

double normalize_angle(double a) {
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

}  // namespace

PatrolPlanner::PatrolPlanner(std::vector<Waypoint> waypoints, PlannerConfig cfg)
    : waypoints_(std::move(waypoints)), cfg_(cfg) {}

ControlCommand PatrolPlanner::step(const Pose2D& pose,
                                   bool obstacle_detected,
                                   bool emergency_stop,
                                   float obstacle_bearing_rad,
                                   bool health_alert) {
  ControlCommand cmd;

  if (emergency_stop) {
    cmd.linear_x = 0.0;
    cmd.angular_z = 0.0;
    cmd.state = "EMERGENCY_STOP";
    return cmd;
  }

  if (obstacle_detected) {
    // Steer away from the closest obstacle bearing
    const double turn_dir = (obstacle_bearing_rad >= 0.0F) ? -1.0 : 1.0;
    cmd.linear_x = 0.08;
    cmd.angular_z = turn_dir * cfg_.max_angular_speed * 0.75;
    cmd.state = health_alert ? "HEALTH_ALERT" : "AVOIDING";
    return cmd;
  }

  if (waypoints_.empty()) {
    cmd.state = health_alert ? "HEALTH_ALERT" : "IDLE";
    return cmd;
  }

  const auto& target = waypoints_[wp_idx_];
  const double dx = target.x - pose.x;
  const double dy = target.y - pose.y;
  const double dist = std::hypot(dx, dy);

  if (dist <= cfg_.waypoint_tolerance_m) {
    wp_idx_ = (wp_idx_ + 1) % waypoints_.size();
  }

  const auto& next_wp = waypoints_[wp_idx_];
  const double ndx = next_wp.x - pose.x;
  const double ndy = next_wp.y - pose.y;
  const double desired_yaw = std::atan2(ndy, ndx);
  const double yaw_err = normalize_angle(desired_yaw - pose.yaw);

  cmd.angular_z = std::clamp(1.6 * yaw_err,
                             -cfg_.max_angular_speed,
                             cfg_.max_angular_speed);
  const double align_factor = std::max(0.0, std::cos(yaw_err));
  cmd.linear_x = cfg_.max_linear_speed * align_factor;
  cmd.state = health_alert ? "HEALTH_ALERT" : "PATROL";
  return cmd;
}

}  // namespace patrol_navigation
