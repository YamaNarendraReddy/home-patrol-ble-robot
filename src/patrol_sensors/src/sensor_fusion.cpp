#include "patrol_sensors/sensor_fusion.hpp"

#include <algorithm>
#include <cmath>

namespace patrol_sensors {

FusionResult fuse_ultrasonic_and_tof(
    float ultrasonic_raw_m,
    float ultrasonic_min_m,
    float ultrasonic_max_m,
    const std::vector<float>& tof_ranges,
    float tof_angle_min_rad,
    float tof_angle_inc_rad,
    float tof_min_m,
    float tof_max_m,
    const FusionConfig& cfg) {
  FusionResult out;
  out.fused_ranges.resize(tof_ranges.size(), std::numeric_limits<float>::infinity());

  const bool us_valid = std::isfinite(ultrasonic_raw_m) &&
                        ultrasonic_raw_m >= ultrasonic_min_m &&
                        ultrasonic_raw_m <= ultrasonic_max_m;
  if (us_valid) {
    out.ultrasonic_range_m = ultrasonic_raw_m + cfg.ultrasonic_offset_x_m;
    out.source_mask |= 0x01;
  }

  float tof_min = std::numeric_limits<float>::infinity();
  float tof_min_bearing = 0.0F;
  bool tof_valid_any = false;

  const float half_us_fov = cfg.ultrasonic_fov_rad * 0.5F;

  for (size_t i = 0; i < tof_ranges.size(); ++i) {
    const float angle = tof_angle_min_rad + static_cast<float>(i) * tof_angle_inc_rad;
    const float r = tof_ranges[i];
    float base_r = std::numeric_limits<float>::infinity();

    if (std::isfinite(r) && r >= tof_min_m && r <= tof_max_m) {
      base_r = r + cfg.tof_offset_x_m * std::cos(angle);
      tof_valid_any = true;
      if (base_r < tof_min) {
        tof_min = base_r;
        tof_min_bearing = angle;
      }
    }

    // Within the forward ultrasonic cone, fuse by taking the conservative
    // minimum so glass/dark obstacles detected only by sonar are respected.
    if (us_valid && std::fabs(angle) <= half_us_fov) {
      base_r = std::min(base_r, out.ultrasonic_range_m);
    }
    out.fused_ranges[i] = base_r;
  }

  if (tof_valid_any) {
    out.tof_min_range_m = tof_min;
    out.source_mask |= 0x02;
  }

  if (us_valid && tof_valid_any) {
    if (out.ultrasonic_range_m < out.tof_min_range_m) {
      out.min_range_m = out.ultrasonic_range_m;
      out.bearing_rad = 0.0F;  // Center of ultrasonic forward cone
    } else {
      out.min_range_m = out.tof_min_range_m;
      out.bearing_rad = tof_min_bearing;
    }
  } else if (tof_valid_any) {
    out.min_range_m = out.tof_min_range_m;
    out.bearing_rad = tof_min_bearing;
  } else if (us_valid) {
    out.min_range_m = out.ultrasonic_range_m;
    out.bearing_rad = 0.0F;
  }

  if (std::isfinite(out.min_range_m)) {
    out.obstacle_detected = out.min_range_m <= cfg.obstacle_threshold_m;
    out.emergency_stop = out.min_range_m <= cfg.emergency_stop_threshold_m;
  }

  return out;
}

}  // namespace patrol_sensors
