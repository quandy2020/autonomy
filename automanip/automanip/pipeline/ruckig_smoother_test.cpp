// Copyright 2026 The Openbot Authors

#include "automanip/pipeline/time_parameterization.hpp"

#include <cmath>
#include <limits>
#include <memory>
#include <vector>

#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/model/simple_robot_model.hpp"
#include "automanip/pipeline/apply_time_parameterization_adapter.hpp"
#include "automanip/pipeline/densify_joint_trajectory_adapter.hpp"
#include "gtest/gtest.h"

namespace automanip {
namespace trajectory {
namespace {

using Path = automsgs::msgs::trajectory_msgs::JointTrajectory;

Path SlidePath() {
  Path path;
  for (int i = 0; i < 3; ++i) {
    automsgs::msgs::sensor_msgs::JointState state;
    SetJointState(&state, {"slide", "wrist"}, {0.1 * i, 0.0});
    state.add_effort(2.0 * i);
    state.add_effort(0);
    AddTrajectoryPoint(&path, state, static_cast<double>(i));
  }
  return path;
}

TimeParameterizationOptions SlideLimits() {
  TimeParameterizationOptions options;
  options.set_max_velocity(1.0);
  options.set_max_acceleration(2.0);
  for (double factor : {0.5, 1.0}) {
    options.add_max_velocity_vector(0.5 * factor);
    options.add_max_acceleration_vector(2.0 * factor);
    options.add_max_jerk_vector(10.0 * factor);
  }
  return options;
}

TEST(TimingAdapter, InvalidScaleFailsWithoutPublishingATimedReplacement) {
  planner::MotionPlanRequest request;
  request.pb.set_acceleration_scale(1.5);
  proto::MotionPlanResponse result;
  result.set_success(true);
  *result.mutable_trajectory() = SlidePath();
  const auto original = result.trajectory().SerializeAsString();
  planner::ApplyTimeParameterizationAdapter adapter;
  EXPECT_FALSE(adapter.Adapt(&request, &result));
  EXPECT_FALSE(result.success());
  EXPECT_EQ(result.error_code(), proto::INVALID_MOTION_PLAN);
  EXPECT_EQ(result.trajectory().SerializeAsString(), original);
}

TEST(TimingAdapter, DensificationKeepsOriginalTimingAndBoundaryDerivatives) {
  planner::MotionPlanRequest request;
  proto::MotionPlanResponse result;
  result.set_success(true);
  *result.mutable_trajectory() = SlidePath();
  auto* first = result.mutable_trajectory()->mutable_points(0);
  first->add_velocities(0);
  first->add_velocities(0);
  first->add_accelerations(0.1);
  first->add_accelerations(0);
  planner::DensifyJointTrajectoryAdapter adapter(0.06);
  ASSERT_TRUE(adapter.Adapt(&request, &result));
  const auto& path = result.trajectory();
  ASSERT_EQ(path.points_size(), 5);
  ASSERT_EQ(path.points(0).accelerations_size(), 2);
  EXPECT_DOUBLE_EQ(path.points(0).accelerations(0), 0.1);
  EXPECT_EQ(path.points(1).velocities_size(), 0);
  EXPECT_DOUBLE_EQ(path.points(1).effort(0), 1);
  EXPECT_DOUBLE_EQ(GetTrajectoryPointTimeSeconds(path, 1), 0.5);
  EXPECT_DOUBLE_EQ(GetTrajectoryPointTimeSeconds(path, 4), 2);
}

TEST(TimingAdapter, UnwindsContinuousWristBeforeTimingAndSmoothing) {
  class Wrist : public model::SimpleRobotModel {
   public:
    Wrist() {
      joints[0].set_name("wrist");
      joints[0].set_type("continuous");
    }
    const std::vector<model::JointModel>& Joints() const override {
      return joints;
    }
    std::vector<model::JointModel> joints{1};
  };
  planner::MotionPlanRequest request;
  request.model = std::make_shared<Wrist>();
  proto::MotionPlanResponse result;
  result.set_success(true);
  for (double angle : {3.1, -3.1}) {
    automsgs::msgs::sensor_msgs::JointState state;
    SetJointState(&state, {"wrist"}, {angle});
    AddTrajectoryPoint(result.mutable_trajectory(), state, 0);
  }
  planner::DensifyJointTrajectoryAdapter densify(0.05);
  ASSERT_TRUE(densify.Adapt(&request, &result));
  ASSERT_EQ(result.trajectory().points_size(), 3);
  EXPECT_NEAR(result.trajectory().points(1).positions(0), std::acos(-1.0), 1e-10);
  planner::ApplyTimeParameterizationAdapter adapter;
  ASSERT_TRUE(adapter.Adapt(&request, &result)) << result.error();
  const auto& path = result.trajectory();
  ASSERT_GE(path.points_size(), 2);
  EXPECT_NEAR(path.points(path.points_size() - 1).positions(0),
              2 * std::acos(-1.0) - 3.1, 1e-9);
  for (const auto& point : path.points()) EXPECT_GT(point.positions(0), 3.0);
}

#ifdef AUTOMANIP_HAS_RUCKIG
TEST(RuckigSmoother, RetainsWaypointsAndDoesNotStopOnStraightRuns) {
  auto path = SlidePath();
  const auto options = SlideLimits();
  ASSERT_TRUE(ApplyRuckigTrajectorySmoothing(&path, options));
  ASSERT_GT(path.points_size(), 3);
  int middle = 0;
  for (int i = 0; i < path.points_size(); ++i) {
    const auto& point = path.points(i);
    ASSERT_EQ(point.positions_size(), 2);
    ASSERT_EQ(point.velocities_size(), 2);
    ASSERT_EQ(point.accelerations_size(), 2);
    ASSERT_EQ(point.effort_size(), 2);
    EXPECT_NEAR(point.positions(1), 0, 1e-10);
    EXPECT_LE(std::abs(point.velocities(0)), 0.25 + 1e-8);
    EXPECT_LE(std::abs(point.accelerations(0)), 1.0 + 1e-8);
    if (point.positions(0) == 0.1) {
      ++middle;
      EXPECT_GT(point.velocities(0), 0);
      EXPECT_DOUBLE_EQ(point.effort(0), 2.0);
    }
    if (i == 0) continue;
    const double dt = GetTrajectoryPointTimeSeconds(path, i) -
                      GetTrajectoryPointTimeSeconds(path, i - 1);
    ASSERT_GT(dt, 0);
    EXPECT_LE(dt, 0.01 + 1e-9);
    const double delta = point.accelerations(0) -
                         path.points(i - 1).accelerations(0);
    EXPECT_LE(std::abs(delta), options.max_jerk_vector(0) * dt + 1e-8);
  }
  EXPECT_EQ(middle, 1);
  const auto& last = path.points(path.points_size() - 1);
  EXPECT_DOUBLE_EQ(last.positions(0), 0.2);
  EXPECT_NEAR(last.velocities(0), 0, 1e-8);
  EXPECT_NEAR(last.accelerations(0), 0, 1e-8);
  EXPECT_DOUBLE_EQ(last.effort(0), 4.0);
}

TEST(RuckigSmoother, ReversalStopsAtTheTurningPointWithoutOvershoot) {
  auto path = SlidePath();
  path.mutable_points(2)->set_positions(0, 0);
  ASSERT_TRUE(ApplyRuckigTrajectorySmoothing(&path, SlideLimits()));
  bool reached = false;
  for (const auto& point : path.points()) {
    EXPECT_GE(point.positions(0), -1e-8);
    EXPECT_LE(point.positions(0), 0.1 + 1e-8);
    if (point.positions(0) == 0.1) {
      reached = true;
      EXPECT_NEAR(point.velocities(0), 0, 1e-8);
    }
  }
  EXPECT_TRUE(reached);
}

TEST(RuckigSmoother, RejectsMalformedLimitsWithoutReplacingInput) {
  auto path = SlidePath();
  const auto before = path.SerializeAsString();
  auto options = SlideLimits();
  options.mutable_max_jerk_vector()->RemoveLast();
  EXPECT_FALSE(ApplyRuckigTrajectorySmoothing(&path, options));
  options.add_max_jerk_vector(std::numeric_limits<double>::quiet_NaN());
  EXPECT_FALSE(ApplyRuckigTrajectorySmoothing(&path, options));
  EXPECT_EQ(path.SerializeAsString(), before);
}

TEST(RuckigSmoother, SynchronizedSlowAxisDoesNotOvershootShortAxis) {
  auto path = SlidePath();
  for (int i = 0; i < path.points_size(); ++i) {
    auto* point = path.mutable_points(i);
    point->set_positions(0, 0.01 * i);
    point->set_positions(1, 1.0 * i);
    SetDurationSeconds(0.1 * i, point->mutable_time_from_start());
  }
  ASSERT_TRUE(ApplyRuckigTrajectorySmoothing(&path, SlideLimits()));
  for (const auto& point : path.points()) {
    const double slide = point.positions(0);
    if (point.positions(1) <= 1.0) {
      EXPECT_GE(slide, -1e-8);
      EXPECT_LE(slide, 0.01 + 1e-8);
    } else {
      EXPECT_GE(slide, 0.01 - 1e-8);
      EXPECT_LE(slide, 0.02 + 1e-8);
    }
  }
}

TEST(RuckigSmoother, LaterSlowAxisDoesNotRetimeCompletedStop) {
  Path path;
  for (int i = 0; i < 4; ++i) {
    automsgs::msgs::sensor_msgs::JointState state;
    const double t = i == 0 ? 0 : 2 + 0.1 * (i - 1);
    SetJointState(&state, {"slide", "wrist"},
                  {i == 0 ? 0.1 : 0.01 * (i - 1), i < 2 ? 0.0 : i - 1.0});
    AddTrajectoryPoint(&path, state, t);
  }
  ASSERT_TRUE(ApplyRuckigTrajectorySmoothing(&path, SlideLimits()));
  int stops = 0;
  double previous = -1;
  for (int i = 0; i < path.points_size(); ++i) {
    const auto& point = path.points(i);
    const double t = GetTrajectoryPointTimeSeconds(path, i);
    EXPECT_GT(t, previous);
    previous = t;
    if (point.positions(0) == 0 && point.positions(1) == 0) {
      ++stops;
      EXPECT_NEAR(t, 2, 1e-8);
      EXPECT_NEAR(point.velocities(0), 0, 1e-8);
      EXPECT_NEAR(point.velocities(1), 0, 1e-8);
    }
  }
  EXPECT_EQ(stops, 1);
  EXPECT_DOUBLE_EQ(path.points(path.points_size() - 1).positions(1), 2);
}

TEST(RuckigSmoother, RejectsMixedUntimedAndTimedEdgesWithoutMutation) {
  auto path = SlidePath();
  path.mutable_points(1)->clear_time_from_start();
  const auto original = path.SerializeAsString();
  EXPECT_FALSE(ApplyRuckigTrajectorySmoothing(&path, SlideLimits()));
  EXPECT_EQ(path.SerializeAsString(), original);
}

TEST(RuckigSmoother, LateTimingFailureCannotExposeAPartialPath) {
  auto path = SlidePath();
  SetDurationSeconds(0.5, path.mutable_points(2)->mutable_time_from_start());
  const auto before = path.SerializeAsString();
  EXPECT_FALSE(ApplyRuckigTrajectorySmoothing(&path, SlideLimits()));
  EXPECT_EQ(path.SerializeAsString(), before);
}
#else
TEST(RuckigSmoother, MissingBackendNeverReportsSmoothingSuccess) {
  auto path = SlidePath();
  const auto before = path.SerializeAsString();
  EXPECT_FALSE(ApplyRuckigTrajectorySmoothing(&path, SlideLimits()));
  EXPECT_EQ(path.SerializeAsString(), before);
}
#endif

}  // namespace
}  // namespace trajectory
}  // namespace automanip
