/*
 * Copyright 2026 The Openbot Authors
 */

#include "gtest/gtest.h"

#include <cmath>
#include <limits>
#include <memory>

#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/model/simple_robot_model.hpp"
#include "automanip/pipeline/apply_time_parameterization_adapter.hpp"
#include "automanip/pipeline/time_parameterization.hpp"
#include "automanip/pipeline/trajectory_validation.hpp"

namespace automanip {
namespace trajectory {
namespace {

using Path = automsgs::msgs::trajectory_msgs::JointTrajectory;

void AddKnot(Path* path, double x, double y, double time) {
  automsgs::msgs::sensor_msgs::JointState state;
  SetJointState(&state, {"slide", "wrist"}, {x, y});
  AddTrajectoryPoint(path, state, time);
}

TEST(QuinticTimeScaling, PreservesStraightMotionAndStopsAtReversal) {
  planner::MotionPlanRequest request;
  request.pb.set_blend_radius(0);
  Path path;
  AddKnot(&path, 0, 0, 0);
  AddKnot(&path, 0.1, -0.2, 0.2);
  AddKnot(&path, 0.3, -0.6, 0.6);
  AddKnot(&path, 0.2, -0.4, 1);
  ASSERT_TRUE(ApplyQuinticTimeScaling(&path, request));
  ASSERT_TRUE(ValidateTimedTrajectory(path, &request));
  bool passed = false, reversed = false;
  for (const auto& p : path.points()) {
    ASSERT_EQ(p.velocities_size(), 2);
    ASSERT_EQ(p.accelerations_size(), 2);
    EXPECT_NEAR(p.positions(1), -2 * p.positions(0), 1e-10);
    EXPECT_GE(p.positions(0), 0);
    EXPECT_LE(p.positions(0), 0.3);
    if (p.positions(0) == 0.1) {
      passed = true;
      EXPECT_GT(p.velocities(0), 0);
    }
    if (p.positions(0) == 0.3) {
      reversed = true;
      EXPECT_DOUBLE_EQ(p.velocities(0), 0);
      EXPECT_DOUBLE_EQ(p.accelerations(0), 0);
    }
  }
  EXPECT_TRUE(passed);
  EXPECT_TRUE(reversed);
  EXPECT_DOUBLE_EQ(path.points(0).velocities(0), 0);
  EXPECT_DOUBLE_EQ(path.points(path.points_size() - 1).velocities(0), 0);
}

TEST(QuinticTimeScaling, CornerStaysInsideRequestedChordTolerance) {
  planner::MotionPlanRequest request;
  for (double tolerance : {0.0, 0.001}) {
    request.pb.set_blend_radius(tolerance);
    Path path;
    AddKnot(&path, 0, 0, 0);
    AddKnot(&path, 0.2, 0, 1);
    AddKnot(&path, 0.4, 0.2, 2);
    ASSERT_TRUE(ApplyQuinticTimeScaling(&path, request));
    bool corner = false;
    for (const auto& p : path.points()) {
      const double x = p.positions(0), y = p.positions(1);
      if (x == 0.2 && y == 0) {
        corner = true;
        if (tolerance == 0) {
          EXPECT_DOUBLE_EQ(p.velocities(0), 0);
        } else {
          EXPECT_GT(p.velocities(0), 0);
        }
      }
      const double deviation =
          x <= 0.2 ? std::abs(y) : std::abs(y - x + 0.2) / std::sqrt(2.0);
      EXPECT_LE(deviation, tolerance + 1e-10);
    }
    EXPECT_TRUE(corner);
  }
}

TEST(QuinticTimeScaling, JerkBoundIncludesPeaksBetweenSamples) {
  class LimitedSlide : public model::SimpleRobotModel {
   public:
    const model::JointLimits* GetJointLimits(
        const std::string& name) const override {
      return name == "slide" ? &limits : nullptr;
    }
    model::JointLimits limits;
  };
  planner::MotionPlanRequest request;
  auto arm = std::make_shared<LimitedSlide>();
  arm->limits.set_has_jerk_limits(true);
  arm->limits.set_max_jerk(0.75);
  request.model = arm;
  Path path;
  AddKnot(&path, 0, 0, 0);
  AddKnot(&path, 0.1, 0, 0.01);
#ifndef AUTOMANIP_HAS_RUCKIG
  proto::MotionPlanResponse response;
  response.set_success(true);
  *response.mutable_trajectory() = path;
  planner::ApplyTimeParameterizationAdapter adapter;
  ASSERT_TRUE(adapter.Adapt(&request, &response)) << response.error();
  ASSERT_GT(response.trajectory().points_size(), 2);
  EXPECT_TRUE(ValidateTimedTrajectory(response.trajectory(), &request));
#endif
  ASSERT_TRUE(ApplyQuinticTimeScaling(&path, request));
  // For a rest-to-rest quintic the endpoint jerk magnitude is 60*d/T^3.
  const double duration =
      GetTrajectoryPointTimeSeconds(path, path.points_size() - 1);
  EXPECT_NEAR(duration, 2.0, 1e-8);
  EXPECT_LE(6 / (duration * duration * duration), 0.75 + 1e-8);
  EXPECT_TRUE(ValidateTimedTrajectory(path, &request));
}

TEST(QuinticTimeScaling, SamplesEffortOnTheStretchedTimeAxis) {
  planner::MotionPlanRequest request;
  Path path;
  AddKnot(&path, 0, 0, 0);
  AddKnot(&path, 0.1, 0, 0.01);
  for (int i = 0; i < 2; ++i) {
    path.mutable_points(i)->add_effort(1 + 2 * i);
    path.mutable_points(i)->add_effort(-1);
  }
  ASSERT_TRUE(ApplyQuinticTimeScaling(&path, request));
  const double duration =
      GetTrajectoryPointTimeSeconds(path, path.points_size() - 1);
  ASSERT_GT(duration, 0.01);
  double previous = 0;
  for (int i = 0; i < path.points_size(); ++i) {
    const double time = GetTrajectoryPointTimeSeconds(path, i);
    EXPECT_LE(time - previous, 0.01 + 1e-9);
    ASSERT_EQ(path.points(i).effort_size(), 2);
    EXPECT_NEAR(path.points(i).effort(0), 1 + 2 * time / duration, 1e-8);
    EXPECT_DOUBLE_EQ(path.points(i).effort(1), -1);
    previous = time;
  }
}

TEST(QuinticTimeScaling, InvalidInputOrSampleBudgetPreservesOriginal) {
  planner::MotionPlanRequest request;
  Path path;
  AddKnot(&path, 0, 0, 0);
  AddKnot(&path, 0.1, 0, 1001);
  auto original = path.SerializeAsString();
  EXPECT_FALSE(ApplyQuinticTimeScaling(&path, request));
  EXPECT_EQ(path.SerializeAsString(), original);
  SetDurationSeconds(1, path.mutable_points(1)->mutable_time_from_start());
  path.mutable_points(0)->add_velocities(0.2);
  path.mutable_points(0)->add_velocities(0);
  original = path.SerializeAsString();
  EXPECT_FALSE(ApplyQuinticTimeScaling(&path, request));
  EXPECT_EQ(path.SerializeAsString(), original);
}

#ifndef AUTOMANIP_HAS_RUCKIG
TEST(QuinticTimeScaling,
     TimingAdapterProducesDynamicsSamplesOnlyWhenRequested) {
  planner::ApplyTimeParameterizationAdapter adapter;
  for (int mode : {0, 1, 2, 3}) {
    planner::MotionPlanRequest request;
    request.check_effort_limits = mode == 1;
    request.retime_for_effort_limits = mode == 2;
    request.inverse_dynamics_feedforward = mode == 3;
    proto::MotionPlanResponse result;
    result.set_success(true);
    AddKnot(result.mutable_trajectory(), 0, 0, 0);
    AddKnot(result.mutable_trajectory(), 0.1, 0, 0);
    ASSERT_TRUE(adapter.Adapt(&request, &result)) << result.error();
    const auto& path = result.trajectory();
    if (!mode) {
      EXPECT_EQ(path.points_size(), 2);
      continue;
    }
    ASSERT_GT(path.points_size(), 2);
    bool accelerated = false;
    for (const auto& point : path.points()) {
      ASSERT_EQ(point.accelerations_size(), 2);
      ASSERT_EQ(point.velocities_size(), 2);
      accelerated |= std::abs(point.accelerations(0)) > 0.01;
    }
    EXPECT_TRUE(accelerated);
  }
}
#endif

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
