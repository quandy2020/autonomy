/*
 * Copyright 2026 The Openbot Authors
 */

#include "gtest/gtest.h"

#include <limits>

#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/pipeline/time_parameterization.hpp"
#include "automanip/pipeline/trajectory_validation.hpp"

namespace automanip {
namespace trajectory {
namespace {

TEST(TimeOptimalTrajectoryGenerationTest, SubThresholdCommandReachesExactGoal) {
  automsgs::msgs::trajectory_msgs::JointTrajectory path;
  for (double q : {0.0, 0.0001, 0.0004}) {
    automsgs::msgs::sensor_msgs::JointState state;
    SetJointState(&state, {"slide"}, {q});
    state.add_velocity(4.5);
    state.add_effort(2.0);
    AddTrajectoryPoint(&path, state, 2)->add_accelerations(9);
  }
  planner::MotionPlanRequest request;
  request.pb.set_max_acceleration(1);
  TimeParameterizationOptions options;
  ASSERT_TRUE(ResolveTimingOptions(request, path, &options));
  ASSERT_TRUE(ApplyTimeOptimalTrajectoryGeneration(&path, options));
  ASSERT_EQ(path.points_size(), 2);
  EXPECT_DOUBLE_EQ(path.points(1).positions(0), 0.0004);
  EXPECT_NEAR(GetTrajectoryPointTimeSeconds(path, 1), 0.04, 1e-9);
  EXPECT_DOUBLE_EQ(path.points(1).effort(0), 2);
  EXPECT_TRUE(ValidateTimedTrajectory(path, &request));
}

TEST(TimeOptimalTrajectoryGenerationTest,
     RetimingDropsObsoleteInteriorDerivatives) {
  automsgs::msgs::trajectory_msgs::JointTrajectory path;
  for (double q : {0.0, 0.08, 0.15, 0.07}) {
    automsgs::msgs::sensor_msgs::JointState state;
    SetJointState(&state, {"slide"}, {q});
    state.add_velocity(-8);
    AddTrajectoryPoint(&path, state, 0)->add_accelerations(20);
  }
  planner::MotionPlanRequest request;
  request.pb.set_max_acceleration(0.4);
  TimeParameterizationOptions options;
  ASSERT_TRUE(ResolveTimingOptions(request, path, &options));
  ASSERT_TRUE(ApplyTimeOptimalTrajectoryGeneration(&path, options));
  std::string reason;
  EXPECT_TRUE(ValidateTimedTrajectory(path, &request, &reason)) << reason;
  EXPECT_EQ(path.points_size(), 4);
}

TEST(TimeOptimalTrajectoryGenerationTest, BadLimitsLeaveOriginalPathUntouched) {
  automsgs::msgs::trajectory_msgs::JointTrajectory path;
  for (double q : {0.0, 0.0, 0.2}) {
    automsgs::msgs::sensor_msgs::JointState state;
    SetJointState(&state, {"slide", "wrist"}, {q, -q});
    AddTrajectoryPoint(&path, state, 3.0);
  }
  const auto original = path.SerializeAsString();
  TimeParameterizationOptions options;
  options.set_max_velocity(1);
  options.set_max_acceleration(1);
  options.add_max_velocity_vector(0.2);
  EXPECT_FALSE(ApplyTimeOptimalTrajectoryGeneration(&path, options));
  options.add_max_velocity_vector(std::numeric_limits<double>::infinity());
  EXPECT_FALSE(ApplyTimeOptimalTrajectoryGeneration(&path, options));
  options.set_max_velocity_vector(1, 0.3);
  options.set_integration_time_step(-1);
  EXPECT_FALSE(ApplyTimeOptimalTrajectoryGeneration(&path, options));
  EXPECT_EQ(path.SerializeAsString(), original);
}

TEST(TimeOptimalTrajectoryGenerationTest, NearDuplicateGoalRetainsExactEndpoint) {
  automsgs::msgs::trajectory_msgs::JointTrajectory path;
  for (double q : {0.0, 0.0008, 0.1, 0.1008}) {
    automsgs::msgs::sensor_msgs::JointState state;
    SetJointState(&state, {"j1", "j2"}, {q, q});
    AddTrajectoryPoint(&path, state, 0);
  }
  TimeParameterizationOptions options;
  options.set_max_velocity(1);
  options.set_max_acceleration(2);
  ASSERT_TRUE(ApplyTimeOptimalTrajectoryGeneration(&path, options));
  ASSERT_EQ(path.points_size(), 2);
  EXPECT_DOUBLE_EQ(path.points(1).positions(0), 0.1008);
  EXPECT_DOUBLE_EQ(path.points(1).positions(1), 0.1008);
}

TEST(TimeOptimalTrajectoryGenerationTest, StationaryPathClearsStaleDerivatives) {
  automsgs::msgs::trajectory_msgs::JointTrajectory path;
  automsgs::msgs::sensor_msgs::JointState state;
  SetJointState(&state, {"j1"}, {0.2});
  state.add_velocity(0.5);
  AddTrajectoryPoint(&path, state, 1)->add_accelerations(0.3);
  AddTrajectoryPoint(&path, state, 2);
  ASSERT_TRUE(ApplyTimeOptimalTrajectoryGeneration(&path, TimeParameterizationOptions{}));
  ASSERT_EQ(path.points_size(), 1);
  EXPECT_DOUBLE_EQ(GetTrajectoryPointTimeSeconds(path, 0), 0);
  EXPECT_DOUBLE_EQ(path.points(0).velocities(0), 0);
  EXPECT_DOUBLE_EQ(path.points(0).accelerations(0), 0);
}

TEST(TimeOptimalTrajectoryGenerationTest, MonotonicTimeAndVelocityBound) {
  automsgs::msgs::trajectory_msgs::JointTrajectory traj;
  automsgs::msgs::sensor_msgs::JointState a;
  SetJointState(&a, {"j1", "j2"}, {0.0, 0.0});
  automsgs::msgs::sensor_msgs::JointState b;
  SetJointState(&b, {"j1", "j2"}, {1.0, -1.0});
  AddTrajectoryPoint(&traj, a, 0.0);
  AddTrajectoryPoint(&traj, b, 0.0);

  TimeParameterizationOptions options;
  options.set_max_velocity(0.5);
  options.set_max_acceleration(100.0);  // not binding for 2-point path
  ASSERT_TRUE(ApplyTimeOptimalTrajectoryGeneration(&traj, options));
  ASSERT_EQ(traj.points_size(), 2);
  EXPECT_GE(GetTrajectoryPointTimeSeconds(traj, 1), GetTrajectoryPointTimeSeconds(traj, 0));
  EXPECT_GT(GetTrajectoryPointTimeSeconds(traj, 1), 0.0);
}

TEST(TimeOptimalTrajectoryGenerationTest, AccelerationExtendsDuration) {
  automsgs::msgs::trajectory_msgs::JointTrajectory traj;
  automsgs::msgs::sensor_msgs::JointState a;
  SetJointState(&a, {"j1"}, {0.0});
  automsgs::msgs::sensor_msgs::JointState mid;
  SetJointState(&mid, {"j1"}, {0.5});
  automsgs::msgs::sensor_msgs::JointState b;
  SetJointState(&b, {"j1"}, {1.0});
  AddTrajectoryPoint(&traj, a, 0.0);
  AddTrajectoryPoint(&traj, mid, 0.0);
  AddTrajectoryPoint(&traj, b, 0.0);

  TimeParameterizationOptions fast;
  fast.set_max_velocity(10.0);
  fast.set_max_acceleration(100.0);
  ASSERT_TRUE(ApplyTimeOptimalTrajectoryGeneration(&traj, fast));
  const double t_fast = GetTrajectoryPointTimeSeconds(traj, traj.points_size() - 1);

  TimeParameterizationOptions slow_acc = fast;
  slow_acc.set_max_acceleration(0.5);
  ASSERT_TRUE(ApplyTimeOptimalTrajectoryGeneration(&traj, slow_acc));
  EXPECT_GT(GetTrajectoryPointTimeSeconds(traj, traj.points_size() - 1), t_fast);
}

TEST(TimeOptimalTrajectoryGenerationTest, ReturnTripKeepsItsOwnTimeInterval) {
  automsgs::msgs::trajectory_msgs::JointTrajectory path;
  for (double position : {0.0, 0.25, 0.5, 0.25, 0.0}) {
    automsgs::msgs::sensor_msgs::JointState state;
    SetJointState(&state, {"slide"}, {position});
    AddTrajectoryPoint(&path, state, 0.0);
  }
  TimeParameterizationOptions options;
  options.set_max_velocity(0.5);
  options.set_max_acceleration(1.0);
  ASSERT_TRUE(ApplyTimeOptimalTrajectoryGeneration(&path, options));
  ASSERT_EQ(path.points_size(), 5);
  for (int i = 1; i < path.points_size(); ++i) {
    const double duration = GetTrajectoryPointTimeSeconds(path, i) -
                            GetTrajectoryPointTimeSeconds(path, i - 1);
    EXPECT_GE(duration, 0.5 - 1e-8) << "segment " << i;
  }
}

TEST(TimeOptimalTrajectoryGenerationTest, PathToleranceCornerBlendRuns) {
  automsgs::msgs::trajectory_msgs::JointTrajectory traj;
  automsgs::msgs::sensor_msgs::JointState a;
  SetJointState(&a, {"j1", "j2"}, {0.0, 0.0});
  automsgs::msgs::sensor_msgs::JointState b;
  SetJointState(&b, {"j1", "j2"}, {1.0, 0.0});
  automsgs::msgs::sensor_msgs::JointState c;
  SetJointState(&c, {"j1", "j2"}, {1.0, 1.0});
  AddTrajectoryPoint(&traj, a, 0.0);
  AddTrajectoryPoint(&traj, b, 0.0);
  AddTrajectoryPoint(&traj, c, 0.0);
  TimeParameterizationOptions options;
  options.set_max_velocity(1.0);
  options.set_max_acceleration(2.0);
  options.set_path_tolerance(0.2);
  ASSERT_TRUE(ApplyTimeOptimalTrajectoryGeneration(&traj, options));
  EXPECT_GT(GetTrajectoryPointTimeSeconds(traj, traj.points_size() - 1), 0.0);
  EXPECT_LE(GetTrajectoryPointTimeSeconds(traj, 0),
            GetTrajectoryPointTimeSeconds(traj, traj.points_size() - 1));
}

}  // namespace
}  // namespace trajectory
}  // namespace automanip
