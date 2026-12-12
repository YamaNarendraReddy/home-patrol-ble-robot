#include <gtest/gtest.h>
#include <limits>
#include <vector>

#include "patrol_sensors/sensor_fusion.hpp"

TEST(SensorFusionTest, UltrasonicOverridesBlindSpotInForwardCone) {
  patrol_sensors::FusionConfig cfg;
  cfg.obstacle_threshold_m = 0.65F;
  cfg.emergency_stop_threshold_m = 0.25F;
  cfg.ultrasonic_offset_x_m = 0.10F;
  cfg.tof_offset_x_m = 0.10F;

  // ToF sees 2.0m (e.g., glass pane), Ultrasonic sees 0.30m -> 0.40m in base_link
  std::vector<float> tof_ranges(5, 2.0F);
  const auto res = patrol_sensors::fuse_ultrasonic_and_tof(
      0.30F, 0.02F, 4.0F,
      tof_ranges, -0.4F, 0.2F, 0.03F, 4.0F, cfg);

  EXPECT_NEAR(res.ultrasonic_range_m, 0.40F, 1e-4F);
  EXPECT_NEAR(res.min_range_m, 0.40F, 1e-4F);
  EXPECT_TRUE(res.obstacle_detected);
  EXPECT_FALSE(res.emergency_stop);
  EXPECT_EQ(res.source_mask, 0x03);
}

TEST(SensorFusionTest, EmergencyStopTriggersBelowThreshold) {
  patrol_sensors::FusionConfig cfg;
  cfg.emergency_stop_threshold_m = 0.25F;
  cfg.ultrasonic_offset_x_m = 0.05F;
  cfg.tof_offset_x_m = 0.05F;

  std::vector<float> tof_ranges = {1.5F, 0.15F, 1.5F};
  const auto res = patrol_sensors::fuse_ultrasonic_and_tof(
      1.2F, 0.02F, 4.0F,
      tof_ranges, -0.5F, 0.5F, 0.03F, 4.0F, cfg);

  EXPECT_TRUE(res.obstacle_detected);
  EXPECT_TRUE(res.emergency_stop);
  EXPECT_NEAR(res.min_range_m, 0.20F, 1e-4F);
  EXPECT_NEAR(res.bearing_rad, 0.0F, 1e-4F);
}

TEST(SensorFusionTest, InvalidInputsProduceNoObstacle) {
  patrol_sensors::FusionConfig cfg;
  const float inf = std::numeric_limits<float>::infinity();
  std::vector<float> tof_ranges = {inf, inf, inf};

  const auto res = patrol_sensors::fuse_ultrasonic_and_tof(
      inf, 0.02F, 4.0F,
      tof_ranges, -0.5F, 0.5F, 0.03F, 4.0F, cfg);

  EXPECT_FALSE(res.obstacle_detected);
  EXPECT_FALSE(res.emergency_stop);
  EXPECT_EQ(res.source_mask, 0);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
