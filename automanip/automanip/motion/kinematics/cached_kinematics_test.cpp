/*
 * Copyright 2026 The Openbot Authors
 */

#include "gtest/gtest.h"

#include <memory>

#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/motion/kinematics/cached_kinematics.hpp"
#include "automanip/motion/kinematics/null_kinematics.hpp"

namespace automanip {
namespace kinematics {
namespace {

TEST(CachedKinematicsTest, SamePoseDoesNotPinTheFirstSeed) {
  CachedKinematics cached(std::make_shared<NullKinematics>(), 8);
  ASSERT_TRUE(cached.Init("arm", "base", "tip"));
  const auto target = MakeIdentityPose();
  automsgs::msgs::sensor_msgs::JointState seed;
  automsgs::msgs::sensor_msgs::JointState solution;
  for (double elbow : {0.8, -0.8}) {
    SetJointState(&seed, {"elbow"}, {elbow});
    ASSERT_EQ(cached.GetPositionIK(target, seed, {}, &solution), ErrorCode::SUCCESS);
    ASSERT_EQ(solution.position_size(), 1);
    EXPECT_DOUBLE_EQ(solution.position(0), elbow);
  }
  EXPECT_EQ(cached.CacheSize(), 2u);
  ASSERT_TRUE(cached.Init("arm", "base", "other_tip"));
  EXPECT_EQ(cached.CacheSize(), 0u);
}

TEST(CachedKinematicsTest, NearbyTargetsAndConsistencyBoundsRemainDistinct) {
  CachedKinematics cached(std::make_shared<NullKinematics>(), 8);
  ASSERT_TRUE(cached.Init("arm", "base", "tip"));
  auto target = MakeIdentityPose();
  automsgs::msgs::sensor_msgs::JointState seed;
  SetJointState(&seed, {"elbow"}, {0.5});
  automsgs::msgs::sensor_msgs::JointState solution;
  common::InverseKinematicsOptions options;
  for (double x : {1.00001, 1.00002}) {
    target.mutable_position()->set_x(x);
    ASSERT_EQ(cached.GetPositionIK(target, seed, options, &solution),
              ErrorCode::SUCCESS);
  }
  options.add_consistency_limits(0.01);
  ASSERT_EQ(cached.GetPositionIK(target, seed, options, &solution),
            ErrorCode::SUCCESS);
  EXPECT_EQ(cached.CacheSize(), 3u);
}

TEST(CachedKinematicsTest, LruEvictsOldest) {
  auto stub = std::make_shared<NullKinematics>();
  ASSERT_TRUE(stub->Init("arm", "base", "tool0"));
  CachedKinematics cached(stub, /*cache_size=*/2);

  automsgs::msgs::sensor_msgs::JointState seed;
  SetJointState(&seed, {"j1"}, {0.0});
  automsgs::msgs::sensor_msgs::JointState sol;

  automsgs::msgs::geometry_msgs::Pose a;
  SetPose(&a, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0);
  automsgs::msgs::geometry_msgs::Pose b;
  SetPose(&b, 2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0);
  automsgs::msgs::geometry_msgs::Pose c;
  SetPose(&c, 3.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0);

  EXPECT_EQ(cached.GetPositionIK(a, seed, common::InverseKinematicsOptions{}, &sol),
      ErrorCode::SUCCESS);
  EXPECT_EQ(cached.GetPositionIK(b, seed, common::InverseKinematicsOptions{}, &sol),
      ErrorCode::SUCCESS);
  EXPECT_EQ(cached.CacheSize(), 2u);
  EXPECT_EQ(cached.GetPositionIK(c, seed, common::InverseKinematicsOptions{}, &sol),
            ErrorCode::SUCCESS);
  EXPECT_EQ(cached.CacheSize(), 2u);

  cached.ClearCache();
  EXPECT_EQ(cached.CacheSize(), 0u);
}

}  // namespace
}  // namespace kinematics
}  // namespace automanip
