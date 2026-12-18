// Copyright 2026 The Openbot Authors
#include "automanip/pipeline/trajectory_validation.hpp"

#include <cmath>
#include <limits>
#include <memory>

#include "automanip/model/error_codes.hpp"
#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/model/simple_robot_model.hpp"
#include "automanip/motion/scene/simple_planning_scene.hpp"
#include "automanip/pipeline/motion_plan_message_conversion.hpp"
#include "automanip/pipeline/planning_pipeline.hpp"
#include "automanip/pipeline/validate_trajectory_path_adapter.hpp"
#include "gtest/gtest.h"

namespace automanip {
namespace trajectory {
namespace {
using Path = automsgs::msgs::trajectory_msgs::JointTrajectory;
using State = automsgs::msgs::sensor_msgs::JointState;

Path Slide(double distance, double duration) {
  Path path;
  State q;
  SetJointState(&q, {"slide"}, {0});
  AddTrajectoryPoint(&path, q, 0);
  q.set_position(0, distance);
  AddTrajectoryPoint(&path, q, duration);
  return path;
}

TEST(TrajectoryValidation, EndpointVelocitiesMustAllowEnoughTimeToBrake) {
  planner::MotionPlanRequest req;
  req.pb.set_max_velocity(1);
  req.pb.set_max_acceleration(2);
  for (double direction : {-1.0, 1.0}) {
    auto path = Slide(direction, 1.45);
    for (auto& point : *path.mutable_points()) point.add_velocities(0);
    // Mean speed is below one, but the two ramps require 1.5 seconds.
    EXPECT_FALSE(ValidateTimedTrajectory(path, &req));
    SetDurationSeconds(1.5, path.mutable_points(1)->mutable_time_from_start());
    EXPECT_TRUE(ValidateTimedTrajectory(path, &req));
  }
}

TEST(TrajectoryValidation, PositionOnlyReversalExceedsAcceleration) {
  planner::MotionPlanRequest req;
  auto path = Slide(0.1, 0.1);
  State q;
  SetJointState(&q, {"slide"}, {0});
  AddTrajectoryPoint(&path, q, 0.2);
  std::string reason;
  EXPECT_FALSE(ValidateTimedTrajectory(path, &req, &reason));
  EXPECT_NE(reason.find("slide"), std::string::npos);
  EXPECT_NE(reason.find("waypoint 2"), std::string::npos);
  SetDurationSeconds(1.1, path.mutable_points(2)->mutable_time_from_start());
  EXPECT_TRUE(ValidateTimedTrajectory(path, &req, &reason));
  EXPECT_TRUE(reason.empty());
}

TEST(TrajectoryValidation, ExplicitJerkRequiresConsistentDerivatives) {
  class SlideModel : public model::SimpleRobotModel {
   public:
    const model::JointLimits* GetJointLimits(
        const std::string& name) const override {
      return name == "slide" ? &limits : nullptr;
    }
    model::JointLimits limits;
  };
  planner::MotionPlanRequest req;
  auto arm = std::make_shared<SlideModel>();
  arm->SetGroupJoints("arm", {"slide"});
  arm->limits.set_has_position_limits(true);
  arm->limits.set_min_position(0);
  arm->limits.set_max_position(0.1);
  arm->limits.set_has_jerk_limits(true);
  arm->limits.set_max_jerk(1);
  req.model = arm;
  req.pb.set_group("arm");
  auto path = Slide(0.02, 1);
  EXPECT_FALSE(ValidateTimedTrajectory(path, &req));
  for (auto& point : *path.mutable_points()) {
    point.add_velocities(0);
    point.add_accelerations(0);
  }
  EXPECT_TRUE(ValidateTimedTrajectory(path, &req));
  // At rest at both ends the largest possible displacement is J*T^3/32.
  path.mutable_points(1)->set_positions(0, 0.05);
  EXPECT_FALSE(ValidateTimedTrajectory(path, &req));
  path.mutable_points(1)->set_positions(0, 0.02);
  path.mutable_points(1)->set_accelerations(0, 1.1);
  EXPECT_FALSE(ValidateTimedTrajectory(path, &req));
  path.mutable_points(1)->set_accelerations(0, 0);
  path.mutable_points(1)->set_velocities(0, 0.3);
  EXPECT_FALSE(ValidateTimedTrajectory(path, &req));
  path.mutable_points(1)->set_velocities(0, 0);
  path.mutable_points(1)->set_positions(0, 0.11);
  EXPECT_FALSE(ValidateTimedTrajectory(path, &req));
  path.set_joint_names(0, "uncontrolled");
  EXPECT_FALSE(ValidateTimedTrajectory(path, &req));
}

TEST(TrajectoryValidation, InvalidWireScaleCannotRevertToFullSpeed) {
  const auto path = Slide(0.6, 1);
  automsgs::msgs::moveit_msgs::MotionPlanRequest msg;
  for (double value :
       {-0.1, 0.5, 1.1, std::numeric_limits<double>::quiet_NaN()}) {
    msg.set_max_velocity_scaling_factor(value);
    const auto req = planner::FromMessage(msg);
    EXPECT_FALSE(ValidateTimedTrajectory(path, &req));
  }
  msg.set_max_velocity_scaling_factor(0);
  const auto defaults = planner::FromMessage(msg);
  EXPECT_TRUE(ValidateTimedTrajectory(path, &defaults));
}

TEST(TrajectoryValidation, WireRoundTripPreservesExecutionFailureReasons) {
  for (auto code :
       {ErrorCode::GOAL_VIOLATES_PATH_CONSTRAINTS,
        ErrorCode::MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE,
        ErrorCode::ROBOT_STATE_STALE, ErrorCode::INVALID_PLANNING_SCENE}) {
    proto::MotionPlanResponse response;
    response.set_error_code(code);
    EXPECT_EQ(planner::FromMessage(planner::ToMessage(response)).error_code(),
              code);
  }
  automsgs::msgs::moveit_msgs::MotionPlanResponse external;
  external.mutable_error_code()->set_val(
      automsgs::msgs::moveit_msgs::MoveItErrorCodes::ABORT);
  EXPECT_EQ(planner::FromMessage(external).error_code(), ErrorCode::FAILURE);
}

class SlidePlanner : public common::PlannerInterface {
 public:
  bool Init(const std::string&) override { return true; }
  proto::MotionPlanResponse Plan(const planner::MotionPlanRequest&) override {
    proto::MotionPlanResponse result;
    result.set_success(true);
    result.set_error_code(ErrorCode::SUCCESS);
    *result.mutable_trajectory() = Slide(0.1, duration);
    return result;
  }
  double duration = 1;
};

TEST(TrajectoryValidation, UntimedNonCartesianPlanCannotBypassAdapters) {
  planner::PlanningPipeline pipeline;
  auto solver = std::make_shared<SlidePlanner>();
  pipeline.SetPlanner(solver);
  planner::MotionPlanRequest req;
  ASSERT_TRUE(pipeline.Plan(req).success());
  solver->duration = 0;
  const auto result = pipeline.Plan(req);
  EXPECT_FALSE(result.success());
  EXPECT_EQ(result.error_code(), ErrorCode::INVALID_MOTION_PLAN);
  EXPECT_EQ(result.trajectory().points_size(), 0);
}

TEST(TrajectoryValidation,
     MutationAfterCollisionAdapterInvalidatesEarlierCheck) {
  class Wall : public scene::SimplePlanningScene {
   public:
    bool IsStateValid(const State& q) const override {
      return q.position(0) < 0.2;
    }
  };
  class MoveGoal : public planner::PlanningRequestAdapter {
   public:
    std::string GetName() const override { return "move_goal"; }
    bool Adapt(planner::MotionPlanRequest*,
               proto::MotionPlanResponse* out) const override {
      out->mutable_trajectory()->mutable_points(1)->set_positions(0, 0.3);
      return true;
    }
  };
  planner::PlanningPipeline pipeline;
  pipeline.SetPlanner(std::make_shared<SlidePlanner>());
  pipeline.AddAdapter(
      std::make_shared<planner::ValidateTrajectoryPathAdapter>());
  planner::MotionPlanRequest req;
  req.scene = std::make_shared<Wall>();
  ASSERT_TRUE(pipeline.Plan(req).success());
  pipeline.AddAdapter(std::make_shared<MoveGoal>());
  const auto result = pipeline.Plan(req);
  EXPECT_FALSE(result.success());
  EXPECT_EQ(result.trajectory().points_size(), 0);
  EXPECT_NE(result.error().find("collision"), std::string::npos);
}

}  // namespace
}  // namespace trajectory
}  // namespace automanip
