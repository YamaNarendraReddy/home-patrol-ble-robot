#pragma once

#include <cstdint>
#include <limits>
#include <vector>

namespace patrol_sensors {

struct FusionConfig {
  float obstacle_threshold_m = 0.65F;
  float emergency_stop_threshold_m = 0.25F;
  float ultrasonic_fov_rad = 0.52F;  // ~30 deg cone
  float ultrasonic_offset_x_m = 0.12F;
  float tof_offset_x_m = 0.10F;
};

struct FusionResult {
  float min_range_m = std::numeric_limits<float>::infinity();
  float ultrasonic_range_m = std::numeric_limits<float>::infinity();
  float tof_min_range_m = std::numeric_limits<float>::infinity();
  float bearing_rad = 0.0F;
  bool obstacle_detected = false;
  bool emergency_stop = false;
  uint8_t source_mask = 0;  // bit 0: ultrasonic, bit 1: ToF LiDAR
  std::vector<float> fused_ranges;
};

/**
 * @brief Fuses wide-cone ultrasonic range with multi-beam ToF LiDAR scan.
 *
 * Ultrasonic catches transparent/dark surfaces missed by optical ToF; ToF
 * provides angular bearing across the forward FOV. Both are offset-adjusted
 * into base_link frame.
 */
FusionResult fuse_ultrasonic_and_tof(
    float ultrasonic_raw_m,
    float ultrasonic_min_m,
    float ultrasonic_max_m,
    const std::vector<float>& tof_ranges,
    float tof_angle_min_rad,
    float tof_angle_inc_rad,
    float tof_min_m,
    float tof_max_m,
    const FusionConfig& cfg);

}  // namespace patrol_sensors
