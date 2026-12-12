#include <gtest/gtest.h>

#include "patrol_navigation/patrol_planner.hpp"

TEST(PatrolPlannerTest, EmergencyStopZerosVelocity) {
  patrol_navigation::PatrolPlanner planner({{2.0, 0.0}});
  const auto cmd = planner.step({0.0, 0.0, 0.0}, true, true, 0.0F, false);
  EXPECT_DOUBLE_EQ(cmd.linear_x, 0.0);
  EXPECT_DOUBLE_EQ(cmd.angular_z, 0.0);
  EXPECT_EQ(cmd.state, "EMERGENCY_STOP");
}

TEST(PatrolPlannerTest, SteersAwayFromRightObstacle) {
  patrol_navigation::PatrolPlanner planner({{2.0, 0.0}});
  const auto cmd = planner.step({0.0, 0.0, 0.0}, true, false, -0.3F, false);
  EXPECT_GT(cmd.angular_z, 0.0);
  EXPECT_EQ(cmd.state, "AVOIDING");
}

TEST(PatrolPlannerTest, AdvancesWaypointOnArrival) {
  patrol_navigation::PatrolPlanner planner({{0.1, 0.0}, {2.0, 0.0}});
  EXPECT_EQ(planner.current_waypoint_idx(), 0u);
  const auto cmd = planner.step({0.05, 0.0, 0.0}, false, false, 0.0F, false);
  EXPECT_EQ(planner.current_waypoint_idx(), 1u);
  EXPECT_GT(cmd.linear_x, 0.0);
  EXPECT_EQ(cmd.state, "PATROL");
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
