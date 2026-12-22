/*
 * Copyright 2026 The Openbot Authors
 *
 * Driver contract: play trajectory, freeze on cancel, keep publishing.
 */

#include "automanip/motion/execution/loopback_joint_driver.hpp"

#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/motion/execution/joint_state_subscriber.hpp"
#include "gtest/gtest.h"

namespace automanip {
namespace execution {
namespace {
using Clock = LoopbackJointDriver::Clock;

automsgs::msgs::trajectory_msgs::JointTrajectory MakePath() {
  automsgs::msgs::trajectory_msgs::JointTrajectory path;
  path.add_joint_names("joint1");
  path.add_joint_names("joint2");
  automsgs::msgs::sensor_msgs::JointState a;
  SetJointState(&a, {"joint1", "joint2"}, {0.0, 0.0});
  AddTrajectoryPoint(&path, a, 0.0);
  SetJointState(&a, {"joint1", "joint2"}, {1.0, -1.0});
  AddTrajectoryPoint(&path, a, 1.0);
  return path;
}

TEST(LoopbackDriver, InterpolatesAndHolds) {
  LoopbackJointDriver driver;
  driver.SetJointNames({"joint1", "joint2"});
  driver.HandleTrajectory(MakePath());
  const auto t0 = Clock::now();
  const auto mid = driver.Step(t0 + std::chrono::milliseconds(500));
  ASSERT_EQ(mid.position_size(), 2);
  EXPECT_NEAR(mid.position(0), 0.5, 0.05);
  EXPECT_NEAR(mid.position(1), -0.5, 0.05);
  EXPECT_TRUE(driver.Following());
  const auto end = driver.Step(t0 + std::chrono::seconds(2));
  EXPECT_NEAR(end.position(0), 1.0, 1e-6);
  EXPECT_FALSE(driver.Following());
}

TEST(LoopbackDriver, CancelFreezesAndKeepsPublishing) {
  LoopbackJointDriver driver;
  driver.SetJointNames({"joint1", "joint2"});
  int published = 0;
  automsgs::msgs::sensor_msgs::JointState last;
  driver.SetSink([&](const auto& state) {
    ++published;
    last = state;
  });
  const auto t0 = Clock::now();
  driver.HandleTrajectory(MakePath());
  driver.Step(t0 + std::chrono::milliseconds(200), true);
  const double q = last.position(0);
  driver.HandleCancel();
  EXPECT_TRUE(driver.CancelRequested());
  EXPECT_FALSE(driver.Following());
  driver.Step(t0 + std::chrono::milliseconds(900), true);
  ASSERT_EQ(last.position_size(), 2);
  EXPECT_NEAR(last.position(0), q, 0.05);
  EXPECT_LT(last.position(0), 0.9);
  EXPECT_GE(published, 2);
}

TEST(JointStateSubscriber, FreshnessWindow) {
  JointStateSubscriber sub;
  EXPECT_FALSE(sub.HasFreshState(std::chrono::milliseconds(250)));
  automsgs::msgs::sensor_msgs::JointState state;
  SetJointState(&state, {"joint1"}, {0.1});
  sub.SetRequiredJoints({"joint1"});
  sub.Update(state);
  EXPECT_TRUE(sub.HasFreshState(std::chrono::milliseconds(250)));
  SetJointState(&state, {"other"}, {0.0});
  sub.Update(state);
  EXPECT_FALSE(sub.HasFreshState(std::chrono::milliseconds(250)));
}

}  // namespace
}  // namespace execution
}  // namespace automanip
