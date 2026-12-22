/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/pipeline/start_bounds_adapter.hpp"

#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "automanip/common/planner_interface.hpp"
#include "automanip/model/error_codes.hpp"
#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/model/robot_model.hpp"
#include "automanip/motion/scene/simple_planning_scene.hpp"
#include "automanip/pipeline/timing_adapter.hpp"
#include "automanip/pipeline/path_constraints_adapter.hpp"
#include "automanip/pipeline/densify_adapter.hpp"
#include "automanip/pipeline/start_collision_adapter.hpp"
#include "automanip/pipeline/planning_pipeline.hpp"
#include "automanip/pipeline/start_state_prefix.hpp"
#include "automanip/pipeline/trajectory_validation.hpp"
#include "automanip/pipeline/validate_path_adapter.hpp"
#include "gtest/gtest.h"

namespace automanip {
namespace planner {
namespace {

using State = automsgs::msgs::sensor_msgs::JointState;
using Path = automsgs::msgs::trajectory_msgs::JointTrajectory;

// Prismatic joint with limits [0, 1].
class SlideModel : public model::RobotModel {
 public:
  SlideModel() : joints_(1) {
    joints_[0].set_name("slide");
    joints_[0].set_type("prismatic");
    auto* limits = joints_[0].mutable_limits();
    limits->set_has_position_limits(true);
    limits->set_min_position(0.0);
    limits->set_max_position(1.0);
  }
  bool Load(const std::string&, const std::string&) override { return true; }
  std::vector<std::string> GetJointNames(const std::string&) const override {
    return {"slide"};
  }
  const std::vector<model::JointModel>& Joints() const override {
    return joints_;
  }
  const model::JointModelGroup* GetJointModelGroup(
      const std::string&) const override {
    return nullptr;
  }
  const model::JointLimits* GetJointLimits(
      const std::string& name) const override {
    return name == "slide" ? &joints_[0].limits() : nullptr;
  }

 private:
  std::vector<model::JointModel> joints_;
};

// Continuous joint without position limits.
class WristModel : public model::RobotModel {
 public:
  WristModel() : joints_(1) {
    joints_[0].set_name("wrist");
    joints_[0].set_type("continuous");
  }
  bool Load(const std::string&, const std::string&) override { return true; }
  std::vector<std::string> GetJointNames(const std::string&) const override {
    return {"wrist"};
  }
  const std::vector<model::JointModel>& Joints() const override {
    return joints_;
  }
  const model::JointModelGroup* GetJointModelGroup(
      const std::string&) const override {
    return nullptr;
  }
  const model::JointLimits* GetJointLimits(
      const std::string&) const override {
    return nullptr;
  }

 private:
  std::vector<model::JointModel> joints_;
};

// Slide plus continuous wrist, used to check multi-joint wrap and clamp.
class TwoJointModel : public model::RobotModel {
 public:
  TwoJointModel() : joints_(2) {
    joints_[0].set_name("slide");
    joints_[0].set_type("prismatic");
    auto* limits = joints_[0].mutable_limits();
    limits->set_has_position_limits(true);
    limits->set_min_position(0.0);
    limits->set_max_position(1.0);
    joints_[1].set_name("wrist");
    joints_[1].set_type("continuous");
  }
  bool Load(const std::string&, const std::string&) override { return true; }
  std::vector<std::string> GetJointNames(const std::string&) const override {
    return {"slide", "wrist"};
  }
  const std::vector<model::JointModel>& Joints() const override {
    return joints_;
  }
  const model::JointModelGroup* GetJointModelGroup(
      const std::string&) const override {
    return nullptr;
  }
  const model::JointLimits* GetJointLimits(
      const std::string& name) const override {
    return name == "slide" ? &joints_[0].limits() : nullptr;
  }

 private:
  std::vector<model::JointModel> joints_;
};

// Valid while the continuous wrist stays below @p threshold.
class WristBelowScene : public scene::SimplePlanningScene {
 public:
  explicit WristBelowScene(double threshold) : threshold_(threshold) {}
  bool IsStateValid(const State& state) const override {
    return state.position_size() > 1 && state.position(1) < threshold_;
  }

 private:
  double threshold_;
};

// Returns [repaired start, goal] so the pipeline can prepend prefixes.
class RepairPlanner : public common::PlannerInterface {
 public:
  bool Init(const std::string&) override { return true; }
  proto::MotionPlanResponse Plan(const MotionPlanRequest& request) override {
    proto::MotionPlanResponse result;
    result.set_success(true);
    result.set_error_code(ErrorCode::SUCCESS);
    auto* path = result.mutable_trajectory();
    path->add_joint_names("slide");
    auto* first = path->add_points();
    first->add_positions(request.pb.start_state().position(0));
    SetDurationSeconds(0.0, first->mutable_time_from_start());
    auto* second = path->add_points();
    second->add_positions(0.9);
    SetDurationSeconds(1.0, second->mutable_time_from_start());
    return result;
  }
};

// Returns [repaired two-joint start, goal] for the stacked-prefix test.
class TwoJointRepairPlanner : public common::PlannerInterface {
 public:
  bool Init(const std::string&) override { return true; }
  proto::MotionPlanResponse Plan(const MotionPlanRequest& request) override {
    proto::MotionPlanResponse result;
    result.set_success(true);
    result.set_error_code(ErrorCode::SUCCESS);
    auto* path = result.mutable_trajectory();
    path->add_joint_names("slide");
    path->add_joint_names("wrist");
    auto* first = path->add_points();
    first->add_positions(request.pb.start_state().position(0));
    first->add_positions(request.pb.start_state().position(1));
    SetDurationSeconds(0.0, first->mutable_time_from_start());
    auto* second = path->add_points();
    second->add_positions(0.9);
    second->add_positions(-0.5);
    SetDurationSeconds(1.0, second->mutable_time_from_start());
    return result;
  }
};

TEST(FixStartStateBounds, ValidStartIsUnchanged) {
  MotionPlanRequest request;
  request.model = std::make_shared<SlideModel>();
  request.scene = std::make_shared<scene::SimplePlanningScene>();
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0.5});
  request.pb.mutable_start_state()->add_velocity(0.3);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStateBoundsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  EXPECT_TRUE(request.start_state_prefixes.empty());
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 0.5);
  EXPECT_EQ(request.pb.start_state().velocity_size(), 1);
}

TEST(FixStartStateBounds, ClampsSlightlyOutOfBoundsAndRecordsPrefix) {
  MotionPlanRequest request;
  request.model = std::make_shared<SlideModel>();
  request.scene = std::make_shared<scene::SimplePlanningScene>();
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {1.03});
  request.pb.mutable_start_state()->add_velocity(0.4);
  request.pb.mutable_start_state()->add_effort(3.0);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStateBoundsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  ASSERT_EQ(request.start_state_prefixes.size(), 1u);
  EXPECT_DOUBLE_EQ(request.start_state_prefixes[0].position(0), 1.03);
  EXPECT_EQ(request.start_state_prefixes[0].velocity_size(), 0);
  EXPECT_EQ(request.start_state_prefixes[0].effort_size(), 0);
  ASSERT_EQ(request.pb.start_state().name_size(), 1);
  EXPECT_EQ(request.pb.start_state().name(0), "slide");
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 1.0);
  EXPECT_EQ(request.pb.start_state().velocity_size(), 0);
  EXPECT_EQ(request.pb.start_state().effort_size(), 0);
}

TEST(FixStartStateBounds, ClampsLowerBoundWithinTolerance) {
  MotionPlanRequest request;
  request.model = std::make_shared<SlideModel>();
  request.scene = std::make_shared<scene::SimplePlanningScene>();
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {-0.04});
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStateBoundsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  ASSERT_EQ(request.start_state_prefixes.size(), 1u);
  EXPECT_DOUBLE_EQ(request.start_state_prefixes[0].position(0), -0.04);
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 0.0);
}

TEST(FixStartStateBounds, SignificantOutOfBoundsNotClamped) {
  MotionPlanRequest request;
  request.model = std::make_shared<SlideModel>();
  request.scene = std::make_shared<scene::SimplePlanningScene>();
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {1.2});
  request.pb.mutable_start_state()->add_velocity(0.4);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStateBoundsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  EXPECT_TRUE(request.start_state_prefixes.empty());
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 1.2);
  EXPECT_EQ(request.pb.start_state().velocity_size(), 1);
}

TEST(FixStartStateBounds, ContinuousJointWrapsWithoutPrefix) {
  MotionPlanRequest request;
  request.model = std::make_shared<WristModel>();
  request.scene = std::make_shared<scene::SimplePlanningScene>();
  SetJointState(request.pb.mutable_start_state(), {"wrist"}, {7.0});
  request.pb.mutable_start_state()->add_velocity(0.2);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStateBoundsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  EXPECT_TRUE(request.start_state_prefixes.empty());
  EXPECT_NEAR(request.pb.start_state().position(0), 7.0 - 2.0 * std::acos(-1.0),
              1e-12);
  EXPECT_EQ(request.pb.start_state().velocity_size(), 0);
}

TEST(FixStartStateBounds, ContinuousJointWithinRangeUnchanged) {
  MotionPlanRequest request;
  request.model = std::make_shared<WristModel>();
  request.scene = std::make_shared<scene::SimplePlanningScene>();
  SetJointState(request.pb.mutable_start_state(), {"wrist"}, {-0.5});
  request.pb.mutable_start_state()->add_velocity(0.2);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStateBoundsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  EXPECT_TRUE(request.start_state_prefixes.empty());
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), -0.5);
  EXPECT_EQ(request.pb.start_state().velocity_size(), 1);
}

TEST(FixStartStateBounds, BoundsErrorParameterControlsTolerance) {
  MotionPlanRequest request;
  request.model = std::make_shared<SlideModel>();
  request.scene = std::make_shared<scene::SimplePlanningScene>();
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {1.15});
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStateBoundsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  EXPECT_TRUE(request.start_state_prefixes.empty());
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 1.15);

  request.start_state_max_bounds_error = 0.2;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  ASSERT_EQ(request.start_state_prefixes.size(), 1u);
  EXPECT_DOUBLE_EQ(request.start_state_prefixes[0].position(0), 1.15);
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 1.0);
}

TEST(FixStartStateBounds, PrefixCapturesPostWrapPreClampState) {
  MotionPlanRequest request;
  request.model = std::make_shared<TwoJointModel>();
  request.scene = std::make_shared<scene::SimplePlanningScene>();
  SetJointState(request.pb.mutable_start_state(), {"slide", "wrist"},
                {1.03, 7.0});
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStateBoundsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  ASSERT_EQ(request.start_state_prefixes.size(), 1u);
  EXPECT_DOUBLE_EQ(request.start_state_prefixes[0].position(0), 1.03);
  EXPECT_NEAR(request.start_state_prefixes[0].position(1),
              7.0 - 2.0 * std::acos(-1.0), 1e-12);
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 1.0);
  EXPECT_NEAR(request.pb.start_state().position(1),
              7.0 - 2.0 * std::acos(-1.0), 1e-12);
}

TEST(FixStartStateBounds, OverlaysSceneStateAndPreservesRequestedJointSet) {
  auto planning_scene = std::make_shared<scene::SimplePlanningScene>();
  State current;
  SetJointState(&current, {"slide", "wrist"}, {1.03, 0.2});
  planning_scene->SetCurrentState(current);
  MotionPlanRequest request;
  request.model = std::make_shared<TwoJointModel>();
  request.scene = planning_scene;
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {1.03});
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStateBoundsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  ASSERT_EQ(request.start_state_prefixes.size(), 1u);
  ASSERT_EQ(request.start_state_prefixes[0].name_size(), 2);
  EXPECT_DOUBLE_EQ(request.start_state_prefixes[0].position(0), 1.03);
  EXPECT_DOUBLE_EQ(request.start_state_prefixes[0].position(1), 0.2);
  ASSERT_EQ(request.pb.start_state().name_size(), 1);
  EXPECT_EQ(request.pb.start_state().name(0), "slide");
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 1.0);
}

TEST(FixStartStateBounds, MissingModelPassesThrough) {
  MotionPlanRequest request;
  request.scene = std::make_shared<scene::SimplePlanningScene>();
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {1.2});
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStateBoundsAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  EXPECT_TRUE(request.start_state_prefixes.empty());
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 1.2);
}

TEST(FixStartStateBounds, PipelinePrependsBoundsPrefixAndRetimes) {
  MotionPlanRequest request;
  request.model = std::make_shared<SlideModel>();
  request.scene = std::make_shared<scene::SimplePlanningScene>();
  request.pb.set_max_velocity(1.0);
  request.pb.set_max_acceleration(2.0);
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {1.03});
  PlanningPipeline pipeline;
  pipeline.SetPlanner(std::make_shared<RepairPlanner>());
  pipeline.AddAdapter(std::make_shared<FixStartStateBoundsAdapter>());
  pipeline.AddAdapter(std::make_shared<ApplyTimeParameterizationAdapter>());
  pipeline.AddAdapter(std::make_shared<ValidateTrajectoryPathAdapter>());
  pipeline.AddAdapter(std::make_shared<CheckPathConstraintsAdapter>());
  const auto result = pipeline.Plan(request);
  ASSERT_TRUE(result.success()) << result.error();
  const auto& path = result.trajectory();
  ASSERT_EQ(path.points_size(), 3);
  EXPECT_DOUBLE_EQ(path.points(0).positions(0), 1.03);
  EXPECT_DOUBLE_EQ(path.points(1).positions(0), 1.0);
  EXPECT_DOUBLE_EQ(path.points(2).positions(0), 0.9);
  EXPECT_DOUBLE_EQ(GetTrajectoryPointTimeSeconds(path, 0), 0.0);
  EXPECT_GT(GetTrajectoryPointTimeSeconds(path, 1), 0.0);
  EXPECT_GT(GetTrajectoryPointTimeSeconds(path, 2),
            GetTrajectoryPointTimeSeconds(path, 1));
}

TEST(FixStartStateBounds, PipelineAcceptsCollapsedRepairedStart) {
  MotionPlanRequest request;
  request.model = std::make_shared<SlideModel>();
  request.scene = std::make_shared<scene::SimplePlanningScene>();
  request.pb.set_max_velocity(1.0);
  request.pb.set_max_acceleration(2.0);
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {1.0005});
  PlanningPipeline pipeline;
  pipeline.SetPlanner(std::make_shared<RepairPlanner>());
  pipeline.AddAdapter(std::make_shared<FixStartStateBoundsAdapter>());
  pipeline.AddAdapter(std::make_shared<ApplyTimeParameterizationAdapter>());
  pipeline.AddAdapter(std::make_shared<ValidateTrajectoryPathAdapter>());
  pipeline.AddAdapter(std::make_shared<CheckPathConstraintsAdapter>());
  const auto result = pipeline.Plan(request);
  ASSERT_TRUE(result.success()) << result.error();
  const auto& path = result.trajectory();
  ASSERT_EQ(path.points_size(), 2);
  EXPECT_DOUBLE_EQ(path.points(0).positions(0), 1.0005);
  EXPECT_DOUBLE_EQ(path.points(1).positions(0), 0.9);
  EXPECT_DOUBLE_EQ(GetTrajectoryPointTimeSeconds(path, 0), 0.0);
  EXPECT_GT(GetTrajectoryPointTimeSeconds(path, 1), 0.0);
}

TEST(FixStartStateBounds, StackedBoundsAndCollisionPrefixesPrependInOrder) {
  MotionPlanRequest request;
  request.model = std::make_shared<TwoJointModel>();
  request.scene = std::make_shared<WristBelowScene>(0.3);
  request.jiggle_fraction = 0.1;
  request.max_sampling_attempts = 1000;
  request.pb.set_max_velocity(1.0);
  request.pb.set_max_acceleration(2.0);
  SetJointState(request.pb.mutable_start_state(), {"slide", "wrist"},
                {1.03, 0.5});
  PlanningPipeline pipeline;
  pipeline.SetPlanner(std::make_shared<TwoJointRepairPlanner>());
  pipeline.AddAdapter(std::make_shared<FixStartStateBoundsAdapter>());
  pipeline.AddAdapter(std::make_shared<FixStartStateCollisionAdapter>());
  pipeline.AddAdapter(std::make_shared<ApplyTimeParameterizationAdapter>());
  pipeline.AddAdapter(std::make_shared<ValidateTrajectoryPathAdapter>());
  pipeline.AddAdapter(std::make_shared<CheckPathConstraintsAdapter>());
  const auto result = pipeline.Plan(request);
  ASSERT_TRUE(result.success()) << result.error();
  const auto& path = result.trajectory();
  ASSERT_EQ(path.points_size(), 4);
  EXPECT_DOUBLE_EQ(path.points(0).positions(0), 1.03);
  EXPECT_DOUBLE_EQ(path.points(0).positions(1), 0.5);
  EXPECT_DOUBLE_EQ(path.points(1).positions(0), 1.0);
  EXPECT_DOUBLE_EQ(path.points(1).positions(1), 0.5);
  EXPECT_GE(path.points(2).positions(0), 0.0);
  EXPECT_LE(path.points(2).positions(0), 1.0);
  EXPECT_LT(path.points(2).positions(1), 0.3);
  EXPECT_DOUBLE_EQ(path.points(3).positions(0), 0.9);
  EXPECT_DOUBLE_EQ(path.points(3).positions(1), -0.5);
  EXPECT_DOUBLE_EQ(GetTrajectoryPointTimeSeconds(path, 0), 0.0);
  for (int i = 1; i < path.points_size(); ++i) {
    EXPECT_GT(GetTrajectoryPointTimeSeconds(path, i),
              GetTrajectoryPointTimeSeconds(path, i - 1));
  }
}

TEST(FixStartStateBounds, ExecutionValidationAllowsOutOfBoundsFirstWaypoint) {
  MotionPlanRequest request;
  request.model = std::make_shared<SlideModel>();
  request.start_state_max_bounds_error = 0.05;
  Path path;
  path.add_joint_names("slide");
  for (const auto& sample : std::vector<std::pair<double, double>>{
           {1.03, 0.0}, {1.0, 0.5}, {0.9, 1.0}}) {
    auto* point = path.add_points();
    point->add_positions(sample.first);
    SetDurationSeconds(sample.second, point->mutable_time_from_start());
  }
  std::string error;
  EXPECT_TRUE(trajectory::ValidateTimedTrajectory(path, &request, &error))
      << error;
  request.start_state_max_bounds_error = 0.02;
  EXPECT_FALSE(trajectory::ValidateTimedTrajectory(path, &request, &error));
  EXPECT_NE(error.find("position limits"), std::string::npos);

  request.start_state_max_bounds_error = 0.05;
  Path interior;
  interior.add_joint_names("slide");
  for (const auto& sample : std::vector<std::pair<double, double>>{
           {1.0, 0.0}, {1.03, 0.5}, {0.9, 1.0}}) {
    auto* point = interior.add_points();
    point->add_positions(sample.first);
    SetDurationSeconds(sample.second, point->mutable_time_from_start());
  }
  EXPECT_FALSE(trajectory::ValidateTimedTrajectory(interior, &request, &error));
  EXPECT_NE(error.find("position limits"), std::string::npos);
}

TEST(FixStartStateBounds, PrefixHelpersHandleMultiplePrefixes) {
  MotionPlanRequest request;
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0.995});
  State first_prefix;
  State second_prefix;
  SetJointState(&first_prefix, {"slide"}, {0.99});
  SetJointState(&second_prefix, {"slide"}, {0.995});
  request.start_state_prefixes = {first_prefix, second_prefix};

  Path path;
  path.add_joint_names("slide");
  for (double q : {0.99, 0.995, 0.9}) {
    auto* point = path.add_points();
    point->add_positions(q);
  }
  EXPECT_EQ(StartStatePrefixPointCount(request, path), 2);
  EXPECT_TRUE(IsStartStatePrefixPoint(request, path));
  const auto trimmed = WithoutStartStatePrefix(request, path);
  ASSERT_EQ(trimmed.points_size(), 1);
  EXPECT_DOUBLE_EQ(trimmed.points(0).positions(0), 0.9);

  Path partial;
  partial.add_joint_names("slide");
  for (double q : {0.99, 0.9}) {
    auto* point = partial.add_points();
    point->add_positions(q);
  }
  EXPECT_EQ(StartStatePrefixPointCount(request, partial), 1);

  Path collapsed;
  collapsed.add_joint_names("slide");
  auto* point = collapsed.add_points();
  point->add_positions(0.99);
  EXPECT_EQ(StartStatePrefixPointCount(request, collapsed), 1);
  const auto repaired = WithoutStartStatePrefix(request, collapsed);
  ASSERT_EQ(repaired.points_size(), 1);
  EXPECT_DOUBLE_EQ(repaired.points(0).positions(0), 0.995);
}

TEST(FixStartStateBounds, PrependStacksPrefixesWithCappedStep) {
  MotionPlanRequest request;
  request.start_state_max_dt = 0.2;
  State first_prefix;
  State second_prefix;
  SetJointState(&first_prefix, {"slide"}, {0.99});
  SetJointState(&second_prefix, {"slide"}, {0.995});
  request.start_state_prefixes = {first_prefix, second_prefix};
  Path path;
  path.add_joint_names("slide");
  auto* p0 = path.add_points();
  p0->add_positions(0.7);
  SetDurationSeconds(0.0, p0->mutable_time_from_start());
  auto* p1 = path.add_points();
  p1->add_positions(0.9);
  SetDurationSeconds(1.0, p1->mutable_time_from_start());
  ASSERT_TRUE(PrependStartStatePrefixes(request, &path));
  ASSERT_EQ(path.points_size(), 4);
  EXPECT_DOUBLE_EQ(path.points(0).positions(0), 0.99);
  EXPECT_DOUBLE_EQ(path.points(1).positions(0), 0.995);
  EXPECT_DOUBLE_EQ(path.points(2).positions(0), 0.7);
  EXPECT_DOUBLE_EQ(path.points(3).positions(0), 0.9);
  EXPECT_DOUBLE_EQ(GetTrajectoryPointTimeSeconds(path, 0), 0.0);
  EXPECT_NEAR(GetTrajectoryPointTimeSeconds(path, 1), 0.2, 1e-6);
  EXPECT_NEAR(GetTrajectoryPointTimeSeconds(path, 2), 0.4, 1e-6);
  EXPECT_NEAR(GetTrajectoryPointTimeSeconds(path, 3), 1.4, 1e-6);
  EXPECT_TRUE(PrependStartStatePrefixes(request, &path));
  EXPECT_EQ(path.points_size(), 4);
}

TEST(FixStartStateBounds, DensifyKeepsAllPrefixesUntouched) {
  MotionPlanRequest request;
  request.model = std::make_shared<SlideModel>();
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0.98});
  State first_prefix;
  State second_prefix;
  SetJointState(&first_prefix, {"slide"}, {0.99});
  SetJointState(&second_prefix, {"slide"}, {0.995});
  request.start_state_prefixes = {first_prefix, second_prefix};
  proto::MotionPlanResponse response;
  response.set_success(true);
  auto* path = response.mutable_trajectory();
  path->add_joint_names("slide");
  for (const auto& sample : std::vector<std::pair<double, double>>{
           {0.99, 0.0}, {0.995, 0.5}, {0.98, 1.0}, {0.9, 1.5}}) {
    auto* point = path->add_points();
    point->add_positions(sample.first);
    SetDurationSeconds(sample.second, point->mutable_time_from_start());
  }
  DensifyJointTrajectoryAdapter adapter(0.02);
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  const auto& dense = response.trajectory();
  ASSERT_GE(dense.points_size(), 5);
  EXPECT_DOUBLE_EQ(dense.points(0).positions(0), 0.99);
  EXPECT_DOUBLE_EQ(dense.points(1).positions(0), 0.995);
  EXPECT_DOUBLE_EQ(dense.points(2).positions(0), 0.98);
  EXPECT_DOUBLE_EQ(dense.points(dense.points_size() - 1).positions(0), 0.9);
}

TEST(CheckStartStateBounds, RejectsOutOfRangeWithoutClamping) {
  MotionPlanRequest request;
  request.model = std::make_shared<SlideModel>();
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {1.03});
  proto::MotionPlanResponse response;
  response.set_success(true);
  EXPECT_FALSE(CheckStartStateBoundsAdapter().Adapt(&request, &response));
  EXPECT_FALSE(response.success());
  EXPECT_EQ(response.error_code(), ErrorCode::INVALID_ROBOT_STATE);
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 1.03);
  EXPECT_TRUE(request.start_state_prefixes.empty());
}

}  // namespace
}  // namespace planner
}  // namespace automanip
