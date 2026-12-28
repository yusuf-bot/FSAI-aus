#include <gtest/gtest.h>

#include <vector>

#include "fsai_control/controller.hpp"

using fsai::Point;

std::vector<Point> line(double slope) {
  std::vector<Point> path;
  for (int i = 0; i < 50; ++i) path.push_back({0.2 * i, slope * 0.2 * i});
  return path;
}

TEST(PurePursuit, GoesStraightOnAStraightPath) {
  EXPECT_NEAR(fsai::purePursuit({0, 0}, 0.0, line(0.0), 3.0), 0.0, 1e-9);
}

TEST(PurePursuit, SteersTowardsThePath) {
  EXPECT_GT(fsai::purePursuit({0, 0}, 0.0, line(0.2), 3.0), 0.0);   // left
  EXPECT_LT(fsai::purePursuit({0, 0}, 0.0, line(-0.2), 3.0), 0.0);  // right
}

TEST(PurePursuit, NeverExceedsTheSteeringLimit) {
  EXPECT_DOUBLE_EQ(fsai::purePursuit({0, 0}, 0.0, line(5.0), 1.2), fsai::kMaxSteer);
}

TEST(SpeedPid, StaysWithinLimitsAndDoesNotWindUp) {
  fsai::SpeedPid pid;
  for (int i = 0; i < 200; ++i) EXPECT_DOUBLE_EQ(pid.update(20.0, 0.0, 0.05), fsai::kMaxAccel);
  // At the target speed it should not keep accelerating because of the past.
  EXPECT_NEAR(pid.update(20.0, 20.0, 0.05), 0.0, 0.1);
}

TEST(DelayCompensator, PredictsTheCarMovingDuringTheDelay) {
  fsai::DelayCompensator delay(0.05);
  const fsai::Pose soon = delay.predict({{0, 0}, 0.0}, 5.0);
  EXPECT_NEAR(soon.position.x, 5.0 * fsai::kDelay, 1e-9);
  EXPECT_NEAR(soon.heading, 0.0, 1e-9);
}
