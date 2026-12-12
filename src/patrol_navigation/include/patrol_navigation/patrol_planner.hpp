#pragma once

#include <cstddef>
#include <string>
#include <vector>

namespace patrol_navigation {

struct Waypoint {
  double x = 0.0;
  double y = 0.0;
};

struct Pose2D {
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

struct ControlCommand {
  double linear_x = 0.0;
  double angular_z = 0.0;
  std::string state = "PATROL";
};

struct PlannerConfig {
  double max_linear_speed = 0.35;
  double max_angular_speed = 1.1;
  double waypoint_tolerance_m = 0.20;
};

/**
 * @brief Deterministic domestic patrol state machine & reactive obstacle avoider.
 */
class PatrolPlanner {
public:
  explicit PatrolPlanner(std::vector<Waypoint> waypoints, PlannerConfig cfg = {});

  ControlCommand step(const Pose2D& pose,
                      bool obstacle_detected,
                      bool emergency_stop,
                      float obstacle_bearing_rad,
                      bool health_alert);

  size_t current_waypoint_idx() const { return wp_idx_; }
  size_t total_waypoints() const { return waypoints_.size(); }

private:
  std::vector<Waypoint> waypoints_;
  PlannerConfig cfg_;
  size_t wp_idx_ = 0;
};

}  // namespace patrol_navigation
