// Copyright 2026 The Openbot Authors
#include "automanip/pipeline/trajectory_validation.hpp"

#include <cmath>
#include <filesystem>
#include <limits>
#include <memory>

#include "automanip/model/error_codes.hpp"
#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/model/simple_robot_model.hpp"
#include "automanip/motion/dynamics/dynamics_solver_factory.hpp"
#include "automanip/motion/scene/collision_object_helpers.hpp"
#include "automanip/motion/scene/simple_planning_scene.hpp"
#include "automanip/pipeline/apply_time_parameterization_adapter.hpp"
#include "automanip/pipeline/motion_plan_message_conversion.hpp"
#include "automanip/pipeline/planning_pipeline.hpp"
#include "automanip/pipeline/validate_trajectory_path_adapter.hpp"
#include "automanip/utils/trajectory_optimize.hpp"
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

TEST(OptimizerPipeline, WireGoalAlternativesRemainSeparateFromPathConstraints) {
  automsgs::msgs::moveit_msgs::MotionPlanRequest wire;
  SetJointState(wire.mutable_start_state(), {"slide", "wrist"}, {0, 0.3});
  auto* path = wire.mutable_path_constraints()->add_joint_constraints();
  path->set_joint_name("slide");
  path->set_tolerance_above(0.1);
  for (double target : {0.4, 0.15}) {
    auto* joint = wire.add_goal_constraints()->add_joint_constraints();
    joint->set_joint_name("slide");
    joint->set_position(target);
    joint->set_tolerance_below(0.06);
    joint->set_tolerance_above(0.01);
  }
  const auto request = planner::FromMessage(wire);
  const auto round_trip = planner::ToMessage(request);
  ASSERT_EQ(round_trip.goal_constraints_size(), 2);
  EXPECT_EQ(round_trip.path_constraints().joint_constraints_size(), 1);
  EXPECT_DOUBLE_EQ(
      round_trip.goal_constraints(1).joint_constraints(0).tolerance_below(),
      0.06);
  planner::ChompParams chomp;
  chomp.num_timesteps = 3;
  chomp.learning_rate = 0;
  planner::StompParams stomp;
  stomp.num_timesteps = 3;
  stomp.noise_stddev = 0;
  for (const auto& result : {utils::PlanOptimized(request, chomp),
                             utils::PlanOptimized(request, stomp)}) {
    ASSERT_TRUE(result.success()) << result.error();
    ASSERT_EQ(result.trajectory().points_size(), 3);
    const auto& end = result.trajectory().points(2);
    EXPECT_NEAR(end.positions(0), 0.1, 1e-12);
    EXPECT_NEAR(end.positions(1), 0.3, 1e-12);
  }
  EXPECT_EQ(request.pb.goal_state().position_size(), 0);
  EXPECT_EQ(request.pb.goal_constraints_size(), 2);
}

TEST(OptimizerPipeline, EndpointIntervalIsCheckedAfterFinalAdapters) {
  planner::PlanningPipeline pipeline;
  pipeline.SetPlanner(std::make_shared<SlidePlanner>());
  planner::MotionPlanRequest request;
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0});
  // The generic endpoint tolerance would accept 0.1 for a goal of 0.1005.
  // A narrower goal constraint must still reject that endpoint.
  auto* joint = request.pb.add_goal_constraints()->add_joint_constraints();
  joint->set_joint_name("slide");
  joint->set_position(0.1005);
  joint->set_tolerance_below(0.0001);
  const auto rejected = pipeline.Plan(request);
  EXPECT_EQ(rejected.error_code(), ErrorCode::INVALID_MOTION_PLAN);
  EXPECT_FALSE(rejected.has_trajectory());
  joint->set_tolerance_below(0.0006);
  EXPECT_TRUE(pipeline.Plan(request).success());
}

TEST(OptimizerPipeline, FailedAlternativeUsesRemainingBudgetForNextGoal) {
  class FirstBlocked : public SlidePlanner {
   public:
    proto::MotionPlanResponse Plan(
        const planner::MotionPlanRequest& request) override {
      EXPECT_EQ(request.pb.goal_constraints_size(), 0);
      EXPECT_EQ(request.pb.max_attempts(), 1);
      ++calls;
      if (calls == 1) {
        EXPECT_DOUBLE_EQ(request.pb.goal_state().position(0), 0.2);
        EXPECT_LE(request.pb.planning_time(), 2.0);
        proto::MotionPlanResponse failure;
        failure.set_error_code(ErrorCode::PLANNING_FAILED);
        return failure;
      }
      EXPECT_DOUBLE_EQ(request.pb.goal_state().position(0), 0.1);
      return SlidePlanner::Plan(request);
    }
    int calls = 0;
  };
  auto solver = std::make_shared<FirstBlocked>();
  planner::PlanningPipeline pipeline;
  pipeline.SetPlanner(solver);
  planner::MotionPlanRequest request;
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0});
  request.pb.set_max_attempts(2);
  request.pb.set_planning_time(4);
  for (double q : {0.2, 0.1}) {
    auto* c = request.pb.add_goal_constraints()->add_joint_constraints();
    c->set_joint_name("slide");
    c->set_position(q);
  }
  const auto result = pipeline.Plan(request);
  ASSERT_TRUE(result.success()) << result.error();
  EXPECT_EQ(solver->calls, 2);
  EXPECT_EQ(request.pb.goal_constraints_size(), 2);
}

TEST(OptimizerPipeline, ToleranceCanAvoidCollisionWithoutMovingAPinnedGoal) {
  class Barrier : public scene::SimplePlanningScene {
   public:
    bool IsStateValid(const State& state) const override {
      return state.position(0) < 0.11;
    }
  };
  planner::MotionPlanRequest request;
  request.scene = std::make_shared<Barrier>();
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0});
  auto* joint = request.pb.add_goal_constraints()->add_joint_constraints();
  joint->set_joint_name("slide");
  joint->set_position(0.12);
  joint->set_tolerance_below(0.02);
  planner::StompParams params;
  params.noise_stddev = 0;
  const auto result = utils::PlanOptimized(request, params);
  ASSERT_TRUE(result.success()) << result.error();
  EXPECT_NEAR(result.trajectory().points(params.num_timesteps - 1).positions(0),
              0.1, 1e-12);
  *request.pb.mutable_reference_trajectory() = Slide(0.12, 1);
  const auto blocked = utils::PlanOptimized(request, params);
  EXPECT_EQ(blocked.error_code(), ErrorCode::GOAL_IN_COLLISION);
  EXPECT_FALSE(blocked.has_trajectory());
}

TEST(OptimizerPipeline, InvalidOrUnsupportedGoalCannotBeSilentlyDropped) {
  planner::MotionPlanRequest request;
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0});
  SetJointState(request.pb.mutable_goal_state(), {"slide"}, {0.1});
  auto* goal = request.pb.add_goal_constraints();
  auto* joint = goal->add_joint_constraints();
  joint->set_joint_name("slide");
  joint->set_position(0.1);
  joint->set_tolerance_above(-0.1);
  EXPECT_EQ(utils::PlanOptimized(request, planner::ChompParams{}).error_code(),
            ErrorCode::INVALID_GOAL_CONSTRAINTS);
  joint->set_tolerance_above(0);
  goal->add_visibility_constraints();
  const auto result = utils::PlanOptimized(request, planner::StompParams{});
  EXPECT_EQ(result.error_code(), ErrorCode::INVALID_GOAL_CONSTRAINTS);
  EXPECT_FALSE(result.has_trajectory());
}

TEST(OptimizerPipeline, WireRoundTripPreservesNamedSeedAndStageOrder) {
  planner::MotionPlanRequest request;
  request.pb.set_planner_id("stomp");
  *request.pb.mutable_reference_trajectory() = Slide(0.1, 1);
  request.pb.add_trajectory_optimizers("chomp");
  request.pb.add_trajectory_optimizers("stomp");
  const auto wire = planner::ToMessage(request);
  ASSERT_EQ(wire.reference_trajectories_size(), 1);
  const auto restored = planner::FromMessage(wire);
  EXPECT_EQ(restored.pb.reference_trajectory().SerializeAsString(),
            request.pb.reference_trajectory().SerializeAsString());
  ASSERT_EQ(restored.pb.trajectory_optimizers_size(), 2);
  EXPECT_EQ(restored.pb.trajectory_optimizers(0), "chomp");
  EXPECT_EQ(restored.pb.trajectory_optimizers(1), "stomp");
}

TEST(OptimizerPipeline, ConstraintSeedAlignsJointNamesAtEveryKnot) {
  automsgs::msgs::moveit_msgs::MotionPlanRequest wire;
  wire.set_planner_id("stomp");
  auto* knots = wire.mutable_trajectory_constraints();
  for (int i = 0; i < 3; ++i) {
    auto* knot = knots->add_constraints();
    for (int j = 0; j < 2; ++j) {
      const bool first = (i + j) % 2 == 0;
      auto* joint = knot->add_joint_constraints();
      joint->set_joint_name(first ? "a" : "b");
      joint->set_position(first ? i : -i);
    }
  }
  const auto request = planner::FromMessage(wire);
  const auto& seed = request.pb.reference_trajectory();
  ASSERT_EQ(seed.points_size(), 3);
  ASSERT_EQ(seed.joint_names_size(), 2);
  EXPECT_EQ(seed.joint_names(0), "a");
  EXPECT_DOUBLE_EQ(seed.points(1).positions(0), 1);
  EXPECT_DOUBLE_EQ(seed.points(1).positions(1), -1);

  knots->mutable_constraints(1)->mutable_joint_constraints(0)->set_joint_name(
      "a");
  const auto duplicate = planner::FromMessage(wire);
  EXPECT_TRUE(duplicate.pb.has_reference_trajectory());
  EXPECT_EQ(duplicate.pb.reference_trajectory().points_size(), 0);
}

TEST(OptimizerPipeline, AmbiguousSeedCannotFallBackToDirectInterpolation) {
  automsgs::msgs::moveit_msgs::MotionPlanRequest wire;
  wire.set_planner_id("chomp");
  SetJointState(wire.mutable_start_state(), {"slide"}, {0});
  SetJointState(wire.mutable_goal_state(), {"slide"}, {0.1});
  for (int i = 0; i < 2; ++i)
    *wire.add_reference_trajectories()->add_joint_trajectory() = Slide(0.1, 1);
  const auto request = planner::FromMessage(wire);
  ASSERT_TRUE(request.pb.has_reference_trajectory());
  EXPECT_EQ(request.pb.reference_trajectory().points_size(), 0);
  for (const auto& result :
       {utils::PlanOptimized(request, planner::ChompParams{}),
        utils::PlanOptimized(request, planner::StompParams{})}) {
    EXPECT_EQ(result.error_code(), ErrorCode::INVALID_MOTION_PLAN);
    EXPECT_FALSE(result.has_trajectory());
  }
}

TEST(OptimizerPipeline, OptimizesBeforeRetimingAndKeepsRequestUnmodified) {
  class CaptureSeed : public SlidePlanner {
   public:
    proto::MotionPlanResponse Plan(
        const planner::MotionPlanRequest& request) override {
      EXPECT_EQ(request.pb.trajectory_optimizers_size(), 0);
      EXPECT_GT(request.pb.planning_time(), 0);
      EXPECT_LE(request.pb.planning_time(), 2);
      return SlidePlanner::Plan(request);
    }
  };
  class CountTiming : public planner::ApplyTimeParameterizationAdapter {
   public:
    bool Adapt(planner::MotionPlanRequest* request,
               proto::MotionPlanResponse* result) const override {
      ++calls;
      // The two-point input must have gained free knots before retiming.
      EXPECT_GT(result->trajectory().points_size(), 2);
      EXPECT_EQ(request->pb.planner_id(), "ompl");
      return ApplyTimeParameterizationAdapter::Adapt(request, result);
    }
    mutable int calls = 0;
  };
  planner::PlanningPipeline pipeline;
  pipeline.SetPlanner(std::make_shared<CaptureSeed>());
  auto timing = std::make_shared<CountTiming>();
  pipeline.AddAdapter(timing);
  planner::MotionPlanRequest request;
  request.pb.set_planner_id("ompl");
  request.pb.set_planning_time(6);
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0});
  SetJointState(request.pb.mutable_goal_state(), {"slide"}, {0.1});
  request.pb.add_trajectory_optimizers("chomp");
  request.pb.add_trajectory_optimizers("stomp");
  const auto before = request.pb.SerializeAsString();
  const auto result = pipeline.Plan(request);
  ASSERT_TRUE(result.success()) << result.error();
  EXPECT_EQ(timing->calls, 1);
  EXPECT_TRUE(ValidateTimedTrajectory(result.trajectory(), &request));
  EXPECT_EQ(request.pb.SerializeAsString(), before);

  // A failed refinement must never leak the primary planner's valid path.
  request.pb.mutable_goal_state()->set_position(0, 0.2);
  const auto failed = pipeline.Plan(request);
  EXPECT_EQ(failed.error_code(), ErrorCode::INVALID_MOTION_PLAN);
  EXPECT_NE(failed.error().find("chomp"), std::string::npos);
  EXPECT_FALSE(failed.has_trajectory());
  EXPECT_EQ(timing->calls, 1);
}

TEST(OptimizerPipeline,
     CancellationSeenByPrimaryStopsRefinementAndPublication) {
  class InterruptingPlanner : public SlidePlanner {
   public:
    proto::MotionPlanResponse Plan(
        const planner::MotionPlanRequest& request) override {
      running = true;
      EXPECT_TRUE(request.StopRequested());
      running = false;
      // Simulate a planner returning its last feasible solution on
      // interruption.
      return SlidePlanner::Plan(request);
    }
    bool running = false;
  };
  auto primary = std::make_shared<InterruptingPlanner>();
  planner::PlanningPipeline pipeline;
  pipeline.SetPlanner(primary);
  pipeline.AddAdapter(
      std::make_shared<planner::ApplyTimeParameterizationAdapter>());
  planner::MotionPlanRequest request;
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0});
  SetJointState(request.pb.mutable_goal_state(), {"slide"}, {0.1});
  request.pb.add_trajectory_optimizers("chomp");
  request.stop_requested = [primary] { return primary->running; };
  const auto result = pipeline.Plan(request);
  EXPECT_EQ(result.error_code(), ErrorCode::PREEMPTED);
  EXPECT_FALSE(result.has_trajectory());
}

TEST(OptimizerPipeline, NegativeWireAttemptCountCannotEnableDefaultRetries) {
  automsgs::msgs::moveit_msgs::MotionPlanRequest wire;
  SetJointState(wire.mutable_start_state(), {"slide"}, {0});
  SetJointState(wire.mutable_goal_state(), {"slide"}, {0.1});
  wire.set_num_planning_attempts(-1);
  const auto request = planner::FromMessage(wire);
  for (const auto& result :
       {utils::PlanOptimized(request, planner::ChompParams{}),
        utils::PlanOptimized(request, planner::StompParams{})}) {
    EXPECT_EQ(result.error_code(), ErrorCode::INVALID_GOAL_CONSTRAINTS);
    EXPECT_FALSE(result.has_trajectory());
  }
}

TEST(OptimizerPipeline, InvalidStageOrExpiredBudgetNeverPublishesSeed) {
  planner::PlanningPipeline pipeline;
  pipeline.SetPlanner(std::make_shared<SlidePlanner>());
  pipeline.AddAdapter(
      std::make_shared<planner::ApplyTimeParameterizationAdapter>());
  planner::MotionPlanRequest request;
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0});
  SetJointState(request.pb.mutable_goal_state(), {"slide"}, {0.1});
  request.pb.add_trajectory_optimizers("ompl");
  const auto invalid = pipeline.Plan(request);
  EXPECT_EQ(invalid.error_code(), ErrorCode::PLANNING_FAILED);
  EXPECT_FALSE(invalid.has_trajectory());
  request.pb.set_trajectory_optimizers(0, "stomp");
  request.pb.add_cartesian_waypoints();
  const auto cartesian = pipeline.Plan(request);
  EXPECT_EQ(cartesian.error_code(), ErrorCode::INVALID_GOAL_CONSTRAINTS);
  EXPECT_FALSE(cartesian.has_trajectory());
  request.pb.clear_cartesian_waypoints();
  pipeline.ClearAdapters();
  const auto untimed = pipeline.Plan(request);
  EXPECT_EQ(untimed.error_code(), ErrorCode::INVALID_MOTION_PLAN);
  EXPECT_FALSE(untimed.has_trajectory());
  pipeline.AddAdapter(
      std::make_shared<planner::ApplyTimeParameterizationAdapter>());
  request.pb.set_planning_time(1e-12);
  const auto expired = pipeline.Plan(request);
  EXPECT_EQ(expired.error_code(), ErrorCode::TIMED_OUT);
  EXPECT_FALSE(expired.has_trajectory());
  request.stop_requested = [] { return true; };
  EXPECT_EQ(pipeline.Plan(request).error_code(), ErrorCode::PREEMPTED);
}

TEST(TrajectoryValidation,
     AValidTimedPathMustAlsoConnectTheRequestedEndpoints) {
  planner::PlanningPipeline pipeline;
  pipeline.SetPlanner(std::make_shared<SlidePlanner>());
  planner::MotionPlanRequest request;
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0});
  SetJointState(request.pb.mutable_goal_state(), {"slide"}, {0.1005});
  request.pb.set_goal_joint_tolerance(0.001);
  EXPECT_TRUE(pipeline.Plan(request).success());
  request.pb.set_goal_joint_tolerance(0.0001);
  auto result = pipeline.Plan(request);
  EXPECT_EQ(result.error_code(), ErrorCode::INVALID_MOTION_PLAN);
  EXPECT_EQ(result.trajectory().points_size(), 0);
  request.pb.mutable_goal_state()->set_position(0, 0.1);
  request.pb.mutable_start_state()->set_position(0, 0.01);
  EXPECT_FALSE(pipeline.Plan(request).success());
}

TEST(TrajectoryValidation, EffortCheckCannotPassUsingZeroTorqueStub) {
  planner::PlanningPipeline pipeline;
  pipeline.SetPlanner(std::make_shared<SlidePlanner>());
  planner::MotionPlanRequest req;
  req.check_effort_limits = true;
  EXPECT_FALSE(pipeline.Plan(req).success());
  req.dynamics = std::make_shared<dynamics::DynamicsSolver>();
  const auto result = pipeline.Plan(req);
  EXPECT_FALSE(result.success());
  EXPECT_EQ(result.trajectory().points_size(), 0);
  EXPECT_NE(result.error().find("backend unavailable"), std::string::npos);
  req.check_effort_limits = false;
  req.inverse_dynamics_feedforward = true;
  EXPECT_FALSE(pipeline.Plan(req).success());
  req.inverse_dynamics_feedforward = false;
  EXPECT_TRUE(pipeline.Plan(req).success());
}

TEST(TrajectoryValidation, OnlyAttachedPayloadsRequireInertia) {
  class InspectContext : public dynamics::DynamicsSolver {
   public:
    bool CheckEffortLimits(const Path&, std::string*,
                           const dynamics::EffortContext& context,
                           double*) const override {
      EXPECT_EQ(context.reference.position_size(), 1);
      EXPECT_EQ(context.payloads.size(), expected_count);
      if (!context.payloads.empty()) {
        EXPECT_EQ(context.payloads.front().attachment.object().id(), "box");
        EXPECT_DOUBLE_EQ(context.payloads.front().inertia.m(), 2);
      }
      return true;
    }
    std::size_t expected_count = 0;
  };
  auto backend = std::make_shared<InspectContext>();
  auto scene = std::make_shared<scene::SimplePlanningScene>();
  State current;
  SetJointState(&current, {"slide"}, {0});
  scene->SetCurrentState(current);
  planner::MotionPlanRequest req;
  req.scene = scene;
  req.check_effort_limits = true;
  req.dynamics = backend;
  planner::PlanningPipeline pipeline;
  pipeline.SetPlanner(std::make_shared<SlidePlanner>());
  automsgs::msgs::moveit_msgs::AttachedCollisionObject box;
  box.set_link_name("tool");
  *box.mutable_object() = scene::MakeSphereObject("box", 0, 0, 0, 0.1);
  scene->AttachObject(box);
  req.payload_inertias["other"].set_m(1);
  const auto missing = pipeline.Plan(req);
  EXPECT_FALSE(missing.success());
  EXPECT_NE(missing.error().find("box"), std::string::npos);
  EXPECT_EQ(missing.trajectory().points_size(), 0);
  req.payload_inertias["box"].set_m(2);
  backend->expected_count = 1;
  EXPECT_TRUE(pipeline.Plan(req).success());
  scene->DetachObject("box");
  backend->expected_count = 0;
  EXPECT_TRUE(pipeline.Plan(req).success());
}

TEST(TrajectoryValidation, RetimingMustRecheckAndNeverRewriteExplicitEfforts) {
  class SuggestStretch : public dynamics::DynamicsSolver {
   public:
    bool CheckEffortLimits(const Path& path, std::string* error,
                           const dynamics::EffortContext&,
                           double* scale) const override {
      if (GetTrajectoryPointTimeSeconds(path, 1) >= 2 && feasible) return true;
      if (scale) *scale = 2;
      if (error) *error = "Too fast";
      return false;
    }
    bool feasible = false;
  };
  auto backend = std::make_shared<SuggestStretch>();
  planner::MotionPlanRequest req;
  req.dynamics = backend;
  req.retime_for_effort_limits = true;
  auto path = Slide(0.1, 1);
  for (auto& point : *path.mutable_points()) {
    point.add_velocities(0);
    point.add_accelerations(0);
  }
  const auto original = path.SerializeAsString();
  EXPECT_FALSE(ApplyEffortLimits(&path, req));
  EXPECT_EQ(path.SerializeAsString(), original);
  backend->feasible = true;
  path.mutable_points(0)->add_effort(3);
  EXPECT_FALSE(ApplyEffortLimits(&path, req));
  EXPECT_EQ(GetTrajectoryPointTimeSeconds(path, 1), 1);
  path.mutable_points(0)->clear_effort();
  EXPECT_TRUE(ApplyEffortLimits(&path, req));
  EXPECT_NEAR(GetTrajectoryPointTimeSeconds(path, 1), 2, 1e-6);
}

#ifdef AUTOMANIP_HAS_PINOCCHIO
auto ContinuousSlideSolver() {
  const auto file =
      std::filesystem::path(__FILE__).parent_path().parent_path() /
      "test_data" / "continuous_slide.urdf";
  return dynamics::CreateDynamicsSolver(file.string(), false);
}

TEST(TrajectoryValidation, ContinuousAngleDoesNotConsumeTheNextJoint) {
  const auto solver = ContinuousSlideSolver();
  ASSERT_NE(solver, nullptr);
  std::vector<double> tau;
  ASSERT_TRUE(solver->GetGravityTorques({0, 0.2}, &tau));
  ASSERT_EQ(tau.size(), 2u);
  // Horizontal lever, 1 kg at 1.2 m. A quarter turn points the slide down.
  EXPECT_NEAR(tau[0], -1.2 * 9.81, 1e-8);
  EXPECT_NEAR(tau[1], 0, 1e-8);
  ASSERT_TRUE(solver->GetGravityTorques({std::acos(-1.0) / 2, 0.2}, &tau));
  EXPECT_NEAR(tau[0], 0, 1e-8);
  EXPECT_NEAR(tau[1], -9.81, 1e-8);
  const auto original = tau;
  EXPECT_FALSE(solver->GetGravityTorques({0}, &tau));
  EXPECT_FALSE(solver->GetGravityTorques({0, 0, 0}, &tau));
  EXPECT_FALSE(solver->GetCoriolisTorques({0, 0}, {1}, &tau));
  EXPECT_FALSE(solver->GetCoriolisTorques(
      {0, 0}, {0, std::numeric_limits<double>::infinity()}, &tau));
  EXPECT_EQ(tau, original);
}

TEST(TrajectoryValidation, BiasFollowsControllerOrderAndKeepsExplicitEffort) {
  const auto solver = ContinuousSlideSolver();
  ASSERT_NE(solver, nullptr);
  Path path;
  State q;
  SetJointState(&q, {"slide", "pitch"}, {0.2, 0});
  AddTrajectoryPoint(&path, q, 0);
  q.add_velocity(0);
  q.add_velocity(2);
  AddTrajectoryPoint(&path, q, 1);
  auto* explicit_point = AddTrajectoryPoint(&path, q, 2);
  explicit_point->add_effort(3);
  explicit_point->add_effort(4);
  ASSERT_TRUE(solver->ApplyBiasTorques(&path));
  for (const auto& point : path.points()) ASSERT_EQ(point.effort_size(), 2);
  EXPECT_NEAR(path.points(0).effort(0), 0, 1e-8);
  EXPECT_NEAR(path.points(0).effort(1), -1.2 * 9.81, 1e-8);
  // Centripetal force is along the slide, not the pitch axis.
  EXPECT_NEAR(path.points(1).effort(0), -1.2 * 4, 1e-8);
  EXPECT_NEAR(path.points(1).effort(1), -1.2 * 9.81, 1e-8);
  EXPECT_EQ(path.points(2).effort(0), 3);
  EXPECT_EQ(path.points(2).effort(1), 4);
}

TEST(TrajectoryValidation, InvalidBiasInputLeavesEarlierSamplesUntouched) {
  const auto solver = ContinuousSlideSolver();
  ASSERT_NE(solver, nullptr);
  Path path;
  State q;
  SetJointState(&q, {"slide", "pitch"}, {0.2, 0});
  AddTrajectoryPoint(&path, q, 0);
  AddTrajectoryPoint(&path, q, 1)->add_velocities(1);
  const auto original = path.SerializeAsString();
  EXPECT_FALSE(solver->ApplyBiasTorques(&path));
  EXPECT_EQ(path.SerializeAsString(), original);
  path.mutable_points(1)->clear_velocities();
  path.set_joint_names(1, "slide");
  EXPECT_FALSE(solver->ApplyBiasTorques(&path));
  path.set_joint_names(1, "unknown");
  EXPECT_FALSE(solver->ApplyBiasTorques(&path));
  EXPECT_EQ(path.points(0).effort_size(), 0);
}

TEST(TrajectoryValidation,
     UniformStretchAccountsForGravityAndPreservesGeometry) {
  const auto file =
      std::filesystem::path(__FILE__).parent_path().parent_path() /
      "test_data" / "pick_place_gantry.urdf";
  planner::MotionPlanRequest req;
  req.dynamics = dynamics::CreateDynamicsSolver(file.string(), false);
  ASSERT_NE(req.dynamics, nullptr);
  req.pb.set_max_velocity(3);
  req.pb.set_max_acceleration(20);
  SetJointState(req.pb.mutable_start_state(), {"travel", "yaw"}, {0.2, 0.0});
  Path path;
  // Quintic rest-to-rest lift over 0.5 s, sampled at quarter intervals.
  for (int i = 0; i <= 4; ++i) {
    const double t = i / 4.0;
    State q;
    SetJointState(&q, {"height"},
                  {0.6 * t * t * t * (10 - 15 * t + 6 * t * t)});
    q.add_velocity(1.2 * 30 * t * t * (1 - t) * (1 - t));
    AddTrajectoryPoint(&path, q, 0.5 * t)
        ->add_accelerations(2.4 * 60 * t * (1 - t) * (1 - 2 * t));
  }
  std::string error;
  ASSERT_TRUE(ValidateTimedTrajectory(path, &req, &error)) << error;
  EXPECT_FALSE(ValidateEffortLimits(path, req, &error));
  req.retime_for_effort_limits = true;
  const auto original = path;
  ASSERT_TRUE(ApplyEffortLimits(&path, req, &error)) << error;
  const double scale = std::sqrt(13.5 / (20 - 9.81));
  EXPECT_NEAR(GetTrajectoryPointTimeSeconds(path, 4), 0.5 * scale, 1e-6);
  EXPECT_NEAR(path.points(2).velocities(0), 2.25 / scale, 1e-6);
  EXPECT_NEAR(path.points(1).accelerations(0), 20 - 9.81, 1e-6);
  for (int i = 0; i <= 4; ++i)
    EXPECT_EQ(path.points(i).positions(0), original.points(i).positions(0));
  EXPECT_TRUE(ValidateEffortLimits(path, req, &error)) << error;
}

TEST(TrajectoryValidation, FixedToolOffsetAndRotatedPayloadComAffectYawEffort) {
  const auto file =
      std::filesystem::path(__FILE__).parent_path().parent_path() /
      "test_data" / "pick_place_gantry.urdf";
  planner::MotionPlanRequest req;
  req.dynamics = dynamics::CreateDynamicsSolver(file.string(), false);
  ASSERT_NE(req.dynamics, nullptr);
  auto scene = std::make_shared<scene::SimplePlanningScene>();
  req.scene = scene;
  State held, moving;
  SetJointState(&held, {"height", "travel"}, {0.2, 0.3});
  scene->SetCurrentState(held);
  SetJointState(&moving, {"yaw"}, {0});
  Path path;
  auto* sample = AddTrajectoryPoint(&path, moving, 0);
  sample->add_velocities(0);
  sample->add_accelerations(11);
  auto& inertia = req.payload_inertias["part"];
  inertia.set_m(1);
  inertia.set_ixx(0.01);
  inertia.set_iyy(0.01);
  inertia.set_izz(0.01);
  inertia.mutable_com()->set_y(-0.5);
  automsgs::msgs::moveit_msgs::AttachedCollisionObject part;
  part.set_link_name("mount");
  *part.mutable_object() = scene::MakeSphereObject("part", 0.25, 0, 0, 0.05);
  scene->AttachObject(part);
  std::string error;
  ASSERT_TRUE(ValidateEffortLimits(path, req, &error)) << error;
  // Rotating local -Y to +X puts the COM 1 m from the yaw axis.
  auto* q =
      part.mutable_object()->mutable_primitive_poses(0)->mutable_orientation();
  q->set_w(std::sqrt(0.5));
  q->set_z(std::sqrt(0.5));
  scene->AttachObject(part);
  EXPECT_FALSE(ValidateEffortLimits(path, req, &error));
  EXPECT_NE(error.find("yaw"), std::string::npos);
}

TEST(TrajectoryValidation,
     PayloadChangesHeldAxisLoadWithoutMutatingTheSharedModel) {
  const auto file =
      std::filesystem::path(__FILE__).parent_path().parent_path() /
      "test_data" / "pick_place_gantry.urdf";
  planner::MotionPlanRequest req;
  req.dynamics = dynamics::CreateDynamicsSolver(file.string(), false);
  ASSERT_NE(req.dynamics, nullptr);
  auto scene = std::make_shared<scene::SimplePlanningScene>();
  req.scene = scene;
  State moving, held;
  SetJointState(&moving, {"travel"}, {0.3});
  Path path;
  auto* sample = AddTrajectoryPoint(&path, moving, 0);
  sample->add_velocities(0);
  sample->add_accelerations(0);
  std::string error;
  EXPECT_FALSE(ValidateEffortLimits(path, req, &error));
  SetJointState(&held, {"yaw", "height"}, {0.2, 0.5});
  scene->SetCurrentState(held);
  ASSERT_TRUE(ValidateEffortLimits(path, req, &error)) << error;

  automsgs::msgs::moveit_msgs::AttachedCollisionObject box;
  box.set_link_name("tool");
  *box.mutable_object() = scene::MakeSphereObject("box", 0.1, 0, 0, 0.05);
  scene->AttachObject(box);
  auto& inertia = req.payload_inertias["box"];
  inertia.set_m(0.5);
  inertia.set_ixx(0.01);
  inertia.set_iyy(0.01);
  inertia.set_izz(0.03);
  EXPECT_FALSE(ValidateEffortLimits(path, req,
                                    &error));  // Impossible principal moments.
  inertia.set_izz(0.01);
  ASSERT_TRUE(ValidateEffortLimits(path, req, &error)) << error;
  // A stationary height axis supports the tool and the entire payload.
  inertia.set_m(1.2);
  EXPECT_FALSE(ValidateEffortLimits(path, req, &error));
  EXPECT_NE(error.find("height"), std::string::npos);
  req.retime_for_effort_limits = true;
  EXPECT_FALSE(ApplyEffortLimits(&path, req, &error));
  EXPECT_NE(error.find("Static load"), std::string::npos);
  scene->DetachObject("box");
  EXPECT_TRUE(ValidateEffortLimits(path, req, &error)) << error;
}

TEST(TrajectoryValidation, PartialBiasUsesHeldJointPositionAndRejectsGaps) {
  planner::MotionPlanRequest req;
  req.dynamics = ContinuousSlideSolver();
  ASSERT_NE(req.dynamics, nullptr);
  Path path;
  State pitch;
  SetJointState(&pitch, {"pitch"}, {0});
  AddTrajectoryPoint(&path, pitch, 0);
  const auto original = path.SerializeAsString();
  EXPECT_FALSE(ApplyBiasTorques(&path, req));
  SetJointState(req.pb.mutable_start_state(), {"slide", "slide"}, {0.1, 0.3});
  EXPECT_FALSE(ApplyBiasTorques(&path, req));
  EXPECT_EQ(path.SerializeAsString(), original);
  SetJointState(req.pb.mutable_start_state(), {"slide"}, {0.3});
  ASSERT_TRUE(ApplyBiasTorques(&path, req));
  ASSERT_EQ(path.points(0).effort_size(), 1);
  EXPECT_NEAR(path.points(0).effort(0), -1.3 * 9.81, 1e-8);
}

TEST(TrajectoryValidation, BiasUsesOnlyTheLoadAttachedDuringThisStroke) {
  const auto file =
      std::filesystem::path(__FILE__).parent_path().parent_path() /
      "test_data" / "pick_place_gantry.urdf";
  planner::MotionPlanRequest req;
  req.dynamics = dynamics::CreateDynamicsSolver(file.string(), false);
  ASSERT_NE(req.dynamics, nullptr);
  auto scene = std::make_shared<scene::SimplePlanningScene>();
  State held, lift;
  SetJointState(&held, {"travel", "yaw"}, {0.2, 0.3});
  scene->SetCurrentState(held);
  SetJointState(&lift, {"height"}, {0.4});
  Path path;
  AddTrajectoryPoint(&path, lift, 0);
  automsgs::msgs::moveit_msgs::AttachedCollisionObject box;
  box.set_link_name("tool");
  *box.mutable_object() = scene::MakeSphereObject("box", 0.1, 0, 0, 0.05);
  scene->AttachObject(box);
  req.scene = scene->Snapshot();
  scene->DetachObject("box");
  std::string error;
  EXPECT_FALSE(ApplyBiasTorques(&path, req, &error));
  EXPECT_NE(error.find("box"), std::string::npos);
  auto& inertia = req.payload_inertias["box"];
  inertia.set_m(1.2);
  inertia.set_ixx(0.01);
  inertia.set_iyy(0.01);
  inertia.set_izz(0.01);
  EXPECT_FALSE(ApplyBiasTorques(&path, req));  // Above the 20 N axis limit.
  EXPECT_EQ(path.points(0).effort_size(), 0);
  inertia.set_m(0.5);
  auto loaded = path;
  ASSERT_TRUE(ApplyBiasTorques(&loaded, req, &error)) << error;
  ASSERT_EQ(loaded.points(0).effort_size(), 1);
  EXPECT_NEAR(loaded.points(0).effort(0), 1.5 * 9.81, 1e-8);
  req.scene = scene->Snapshot();
  ASSERT_TRUE(ApplyBiasTorques(&path, req, &error)) << error;
  ASSERT_EQ(path.points(0).effort_size(), 1);
  EXPECT_NEAR(path.points(0).effort(0), 9.81, 1e-8);
}

TEST(TrajectoryValidation,
     InverseFeedforwardUsesLoadedAccelerationAndKeepsCommands) {
  const auto file =
      std::filesystem::path(__FILE__).parent_path().parent_path() /
      "test_data" / "pick_place_gantry.urdf";
  planner::MotionPlanRequest req;
  req.dynamics = dynamics::CreateDynamicsSolver(file.string(), false);
  ASSERT_NE(req.dynamics, nullptr);
  auto scene = std::make_shared<scene::SimplePlanningScene>();
  State held, lift;
  SetJointState(&held, {"yaw", "travel"}, {0, 0});
  scene->SetCurrentState(held);
  automsgs::msgs::moveit_msgs::AttachedCollisionObject box;
  box.set_link_name("tool");
  *box.mutable_object() = scene::MakeSphereObject("box", 0.1, 0, 0, 0.05);
  scene->AttachObject(box);
  req.scene = scene;
  auto& inertia = req.payload_inertias["box"];
  inertia.set_m(0.5);
  inertia.set_ixx(0.01);
  inertia.set_iyy(0.01);
  inertia.set_izz(0.01);
  Path path;
  SetJointState(&lift, {"height"}, {0.2});
  lift.add_velocity(0);
  AddTrajectoryPoint(&path, lift, 0)->add_accelerations(2);
  auto* last = AddTrajectoryPoint(&path, lift, 1);
  last->add_accelerations(0);
  last->add_effort(12);
  auto bias = path;
  ASSERT_TRUE(ApplyBiasTorques(&bias, req));
  ASSERT_EQ(bias.points(0).effort_size(), 1);
  EXPECT_NEAR(bias.points(0).effort(0), 1.5 * 9.81, 1e-8);
  ASSERT_TRUE(ApplyInverseDynamics(&path, req));
  ASSERT_EQ(path.points(0).effort_size(), 1);
  EXPECT_NEAR(path.points(0).effort(0), 1.5 * (9.81 + 2), 1e-8);
  EXPECT_DOUBLE_EQ(path.points(1).effort(0), 12);
}

TEST(TrajectoryValidation,
     MissingDerivativeOrOverloadCannotLeavePartialCommands) {
  planner::MotionPlanRequest req;
  req.dynamics = ContinuousSlideSolver();
  ASSERT_NE(req.dynamics, nullptr);
  SetJointState(req.pb.mutable_start_state(), {"pitch"}, {0});
  auto path = Slide(0.1, 1);
  for (auto& pt : *path.mutable_points()) pt.add_velocities(0);
  path.mutable_points(0)->add_accelerations(1);
  const auto reject = [&] {
    const auto before = path.SerializeAsString();
    EXPECT_FALSE(ApplyInverseDynamics(&path, req));
    EXPECT_EQ(path.SerializeAsString(), before);
  };
  reject();
  path.mutable_points(1)->add_accelerations(21);
  reject();
  path.mutable_points(1)->set_accelerations(0, 0);
  path.mutable_points(1)->add_effort(21);
  reject();
  EXPECT_FALSE(ValidateEffortLimits(path, req));
}

TEST(TrajectoryValidation, InverseDynamicsUsesNamedAxesAndIncludesGravity) {
  const auto file =
      std::filesystem::path(__FILE__).parent_path().parent_path() /
      "test_data" / "pick_place_gantry.urdf";
  const auto backend = dynamics::CreateDynamicsSolver(file.string(), false);
  ASSERT_NE(backend, nullptr);
  Path path;
  State q;
  SetJointState(&q, {"yaw", "travel", "height"}, {0.4, 0.2, 0.3});
  auto* point = AddTrajectoryPoint(&path, q, 0);
  for (int i = 0; i < 3; ++i) {
    point->add_velocities(0);
    point->add_accelerations(0);
  }
  std::string error;
  ASSERT_TRUE(backend->CheckEffortLimits(path, &error)) << error;
  // One kilogram accelerated horizontally needs 15 N, vertically over 24 N.
  point->set_accelerations(1, 15);
  EXPECT_TRUE(backend->CheckEffortLimits(path, &error)) << error;
  point->set_accelerations(1, 0);
  point->set_accelerations(2, 15);
  EXPECT_FALSE(backend->CheckEffortLimits(path, &error));
  EXPECT_NE(error.find("height"), std::string::npos);
  point->clear_accelerations();
  EXPECT_FALSE(backend->CheckEffortLimits(path, &error));
}
#endif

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
