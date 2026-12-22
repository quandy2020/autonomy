/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/pipeline/start_collision_adapter.hpp"

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "automanip/common/planner_interface.hpp"
#include "automanip/constraints/constraint_samplers.hpp"
#include "automanip/model/error_codes.hpp"
#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/model/robot_model.hpp"
#include "automanip/motion/scene/simple_planning_scene.hpp"
#include "automanip/pipeline/timing_adapter.hpp"
#include "automanip/pipeline/path_constraints_adapter.hpp"
#include "automanip/pipeline/densify_adapter.hpp"
#include "automanip/pipeline/planning_pipeline.hpp"
#include "automanip/pipeline/start_state_prefix.hpp"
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

// Slide plus continuous wrist, used to check multi-joint jiggle and overlay.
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

// Two prismatic joints with very different extents: [0, 1] and [0, 100].
class WideSlideModel : public model::RobotModel {
 public:
  WideSlideModel() : joints_(2) {
    joints_[0].set_name("small");
    joints_[0].set_type("prismatic");
    auto* small = joints_[0].mutable_limits();
    small->set_has_position_limits(true);
    small->set_min_position(0.0);
    small->set_max_position(1.0);
    joints_[1].set_name("large");
    joints_[1].set_type("prismatic");
    auto* large = joints_[1].mutable_limits();
    large->set_has_position_limits(true);
    large->set_min_position(0.0);
    large->set_max_position(100.0);
  }
  bool Load(const std::string&, const std::string&) override { return true; }
  std::vector<std::string> GetJointNames(const std::string&) const override {
    return {"small", "large"};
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
    if (name == "small") return &joints_[0].limits();
    if (name == "large") return &joints_[1].limits();
    return nullptr;
  }

 private:
  std::vector<model::JointModel> joints_;
};

// Occupied below @p threshold on the slide axis.
class SlideThresholdScene : public scene::SimplePlanningScene {
 public:
  explicit SlideThresholdScene(double threshold) : threshold_(threshold) {}
  bool IsStateValid(const State& state) const override {
    return state.position_size() > 0 && state.position(0) >= threshold_;
  }

 private:
  double threshold_;
};

// Only negative wrist angles are free; requires continuous wrap to reach.
class WristNegativeScene : public scene::SimplePlanningScene {
 public:
  bool IsStateValid(const State& state) const override {
    return state.position_size() > 0 && state.position(0) < 0.0;
  }
};

// Records every validity query and rejects all states so the adapter's
// sampled candidate can be inspected without repairing the request.
class RecordingScene : public scene::SimplePlanningScene {
 public:
  bool IsStateValid(const State& state) const override {
    states.push_back(state);
    return false;
  }
  mutable std::vector<State> states;
};

// Returns [repaired start, goal] so the pipeline can prepend the prefix.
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

TEST(FixStartStateCollision, ValidStartIsUnchanged) {
  MotionPlanRequest request;
  request.model = std::make_shared<SlideModel>();
  request.scene = std::make_shared<scene::SimplePlanningScene>();
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0.5});
  request.pb.mutable_start_state()->add_velocity(0.3);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStateCollisionAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  EXPECT_TRUE(request.start_state_prefixes.empty());
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 0.5);
  EXPECT_EQ(request.pb.start_state().velocity_size(), 1);
}

TEST(FixStartStateCollision, RepairsCollidingStartAndKeepsPrefix) {
  MotionPlanRequest request;
  request.model = std::make_shared<SlideModel>();
  request.scene = std::make_shared<SlideThresholdScene>(0.505);
  request.jiggle_fraction = 0.02;
  request.max_sampling_attempts = 100;
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0.5});
  request.pb.mutable_start_state()->add_velocity(0.4);
  request.pb.mutable_start_state()->add_effort(3.0);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStateCollisionAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  ASSERT_EQ(request.start_state_prefixes.size(), 1u);
  EXPECT_DOUBLE_EQ(request.start_state_prefixes[0].position(0), 0.5);
  EXPECT_EQ(request.start_state_prefixes[0].velocity_size(), 0);
  EXPECT_EQ(request.start_state_prefixes[0].effort_size(), 0);
  ASSERT_EQ(request.pb.start_state().name_size(), 1);
  EXPECT_EQ(request.pb.start_state().name(0), "slide");
  const double repaired = request.pb.start_state().position(0);
  EXPECT_GE(repaired, 0.505);
  EXPECT_LE(repaired, 0.52 + 1e-12);
  EXPECT_EQ(request.pb.start_state().velocity_size(), 0);
  EXPECT_EQ(request.pb.start_state().effort_size(), 0);
}

TEST(FixStartStateCollision, ClampsBoundedJointToLimit) {
  MotionPlanRequest request;
  request.model = std::make_shared<SlideModel>();
  request.scene = std::make_shared<SlideThresholdScene>(1.0);
  request.jiggle_fraction = 1.0;  // radius equals the full joint extent
  request.max_sampling_attempts = 1000;
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0.5});
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStateCollisionAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  ASSERT_EQ(request.start_state_prefixes.size(), 1u);
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 1.0);
}

TEST(FixStartStateCollision, JiggleRangeScalesWithEachJointExtent) {
  MotionPlanRequest request;
  request.model = std::make_shared<WideSlideModel>();
  auto scene = std::make_shared<RecordingScene>();
  request.scene = scene;
  request.jiggle_fraction = 0.2;
  request.max_sampling_attempts = 1;
  SetJointState(request.pb.mutable_start_state(), {"small", "large"},
                {0.5, 50.0});
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStateCollisionAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  ASSERT_EQ(scene->states.size(), 2u);
  const auto& candidate = scene->states.back();
  ASSERT_EQ(candidate.position_size(), 2);
  // Old behavior used the largest extent (100 * 0.2 = 20) for both joints,
  // which would clamp the small joint to 0 or 1 (displacement 0.5).
  EXPECT_LE(std::abs(candidate.position(0) - 0.5), 0.2 + 1e-9);
  EXPECT_LE(std::abs(candidate.position(1) - 50.0), 20.0 + 1e-9);
}

TEST(FixStartStateCollision, WrapsContinuousJointIntoRange) {
  MotionPlanRequest request;
  request.model = std::make_shared<WristModel>();
  request.scene = std::make_shared<WristNegativeScene>();
  request.jiggle_fraction = 0.5;
  request.max_sampling_attempts = 100;
  SetJointState(request.pb.mutable_start_state(), {"wrist"}, {3.0});
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStateCollisionAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  ASSERT_EQ(request.start_state_prefixes.size(), 1u);
  const double repaired = request.pb.start_state().position(0);
  EXPECT_LT(repaired, 0.0);
  EXPECT_GE(repaired, -std::acos(-1.0));
}

TEST(FixStartStateCollision, UnrecoverableStartPassesThrough) {
  MotionPlanRequest request;
  request.model = std::make_shared<SlideModel>();
  request.scene = std::make_shared<SlideThresholdScene>(0.9);
  request.jiggle_fraction = 0.02;  // radius 0.02 cannot reach 0.9
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0.5});
  request.pb.mutable_start_state()->add_velocity(0.2);
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStateCollisionAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  EXPECT_TRUE(request.start_state_prefixes.empty());
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 0.5);
  EXPECT_EQ(request.pb.start_state().velocity_size(), 1);
}

TEST(FixStartStateCollision, MissingModelPassesThrough) {
  MotionPlanRequest request;
  request.scene = std::make_shared<SlideThresholdScene>(0.9);
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0.5});
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStateCollisionAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  EXPECT_TRUE(request.start_state_prefixes.empty());
  EXPECT_DOUBLE_EQ(request.pb.start_state().position(0), 0.5);
}

TEST(FixStartStateCollision, OverlaysSceneStateAndPreservesRequestedJointSet) {
  auto scene = std::make_shared<SlideThresholdScene>(0.505);
  State current;
  SetJointState(&current, {"slide", "wrist"}, {0.5, 0.2});
  scene->SetCurrentState(current);
  MotionPlanRequest request;
  request.model = std::make_shared<TwoJointModel>();
  request.scene = scene;
  request.jiggle_fraction = 0.02;
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0.5});
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixStartStateCollisionAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  ASSERT_EQ(request.start_state_prefixes.size(), 1u);
  ASSERT_EQ(request.start_state_prefixes[0].name_size(), 2);
  EXPECT_DOUBLE_EQ(request.start_state_prefixes[0].position(0), 0.5);
  EXPECT_DOUBLE_EQ(request.start_state_prefixes[0].position(1), 0.2);
  ASSERT_EQ(request.pb.start_state().name_size(), 1);
  EXPECT_EQ(request.pb.start_state().name(0), "slide");
  EXPECT_GE(request.pb.start_state().position(0), 0.505);
}

TEST(FixStartStateCollision, PipelinePrependsPrefixAndRetimes) {
  MotionPlanRequest request;
  request.model = std::make_shared<SlideModel>();
  request.scene = std::make_shared<SlideThresholdScene>(0.505);
  request.pb.set_max_velocity(1.0);
  request.pb.set_max_acceleration(2.0);
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0.5});
  PlanningPipeline pipeline;
  pipeline.SetPlanner(std::make_shared<RepairPlanner>());
  pipeline.AddAdapter(std::make_shared<FixStartStateCollisionAdapter>());
  pipeline.AddAdapter(std::make_shared<ApplyTimeParameterizationAdapter>());
  pipeline.AddAdapter(std::make_shared<ValidateTrajectoryPathAdapter>());
  pipeline.AddAdapter(std::make_shared<CheckPathConstraintsAdapter>());
  const auto result = pipeline.Plan(request);
  ASSERT_TRUE(result.success()) << result.error();
  const auto& path = result.trajectory();
  ASSERT_EQ(path.points_size(), 3);
  EXPECT_DOUBLE_EQ(path.points(0).positions(0), 0.5);
  EXPECT_GE(path.points(1).positions(0), 0.505);
  EXPECT_DOUBLE_EQ(path.points(2).positions(0), 0.9);
  EXPECT_DOUBLE_EQ(GetTrajectoryPointTimeSeconds(path, 0), 0.0);
  EXPECT_GT(GetTrajectoryPointTimeSeconds(path, 1), 0.0);
  EXPECT_GT(GetTrajectoryPointTimeSeconds(path, 2),
            GetTrajectoryPointTimeSeconds(path, 1));
}

TEST(FixStartStateCollision, DensifyKeepsPrefixUntouched) {
  MotionPlanRequest request;
  request.model = std::make_shared<SlideModel>();
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0.7});
  State prefix;
  SetJointState(&prefix, {"slide"}, {0.5});
  request.start_state_prefixes = {prefix};
  proto::MotionPlanResponse response;
  response.set_success(true);
  auto* path = response.mutable_trajectory();
  path->add_joint_names("slide");
  auto* p0 = path->add_points();
  p0->add_positions(0.5);
  SetDurationSeconds(0.0, p0->mutable_time_from_start());
  auto* p1 = path->add_points();
  p1->add_positions(0.7);
  SetDurationSeconds(0.5, p1->mutable_time_from_start());
  auto* p2 = path->add_points();
  p2->add_positions(0.9);
  SetDurationSeconds(1.5, p2->mutable_time_from_start());
  DensifyJointTrajectoryAdapter adapter(0.1);
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  const auto& dense = response.trajectory();
  ASSERT_GE(dense.points_size(), 4);
  EXPECT_DOUBLE_EQ(dense.points(0).positions(0), 0.5);
  EXPECT_DOUBLE_EQ(dense.points(1).positions(0), 0.7);
  for (int i = 1; i + 1 < dense.points_size(); ++i) {
    EXPECT_GE(dense.points(i).positions(0), 0.7 - 1e-12);
  }
  EXPECT_DOUBLE_EQ(dense.points(dense.points_size() - 1).positions(0), 0.9);
}

TEST(FixStartStateCollision, PathConstraintsSkipPrefixWaypoint) {
  MotionPlanRequest request;
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0.53});
  State prefix;
  SetJointState(&prefix, {"slide"}, {0.5});
  request.start_state_prefixes = {prefix};
  auto* joint = request.pb.add_joint_constraints();
  joint->set_joint_name("slide");
  joint->set_position(0.735);
  joint->set_tolerance_below(0.215);
  joint->set_tolerance_above(0.215);
  Path path;
  path.add_joint_names("slide");
  for (double q : {0.5, 0.53, 0.9}) {
    auto* point = path.add_points();
    point->add_positions(q);
  }
  EXPECT_TRUE(constraints::SatisfiesPathConstraints(request, path));
  // Without the recorded prefix the same trajectory violates the constraint.
  request.start_state_prefixes.clear();
  EXPECT_FALSE(constraints::SatisfiesPathConstraints(request, path));
}

TEST(FixStartStateCollision, ValidatePathSkipsPrefixWaypoint) {
  MotionPlanRequest request;
  request.scene = std::make_shared<SlideThresholdScene>(0.52);
  State prefix;
  SetJointState(&prefix, {"slide"}, {0.5});
  request.start_state_prefixes = {prefix};
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0.53});
  proto::MotionPlanResponse response;
  response.set_success(true);
  auto* path = response.mutable_trajectory();
  path->add_joint_names("slide");
  for (double q : {0.5, 0.53, 0.9}) {
    auto* point = path->add_points();
    point->add_positions(q);
  }
  ValidateTrajectoryPathAdapter adapter;
  EXPECT_TRUE(adapter.Adapt(&request, &response));
  EXPECT_TRUE(response.success());
}

TEST(FixStartStateCollision, CollapsedSinglePointChecksRepairedStart) {
  MotionPlanRequest request;
  request.scene = std::make_shared<SlideThresholdScene>(0.52);
  State prefix;
  SetJointState(&prefix, {"slide"}, {0.5});
  request.start_state_prefixes = {prefix};
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0.53});
  Path path;
  path.add_joint_names("slide");
  auto* point = path.add_points();
  point->add_positions(0.5);
  const auto trimmed = WithoutStartStatePrefix(request, path);
  ASSERT_EQ(trimmed.points_size(), 1);
  EXPECT_DOUBLE_EQ(trimmed.points(0).positions(0), 0.53);
  // A repaired start that is itself invalid must not be masked by collapsing.
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0.51});
  const auto invalid = WithoutStartStatePrefix(request, path);
  ASSERT_EQ(invalid.points_size(), 1);
  EXPECT_DOUBLE_EQ(invalid.points(0).positions(0), 0.51);
}

TEST(FixStartStateCollision, PrependUsesCappedAverageStep) {
  MotionPlanRequest request;
  request.start_state_max_dt = 0.2;
  State prefix;
  SetJointState(&prefix, {"slide"}, {0.5});
  request.start_state_prefixes = {prefix};
  Path path;
  path.add_joint_names("slide");
  auto* p0 = path.add_points();
  p0->add_positions(0.7);
  SetDurationSeconds(0.0, p0->mutable_time_from_start());
  auto* p1 = path.add_points();
  p1->add_positions(0.9);
  SetDurationSeconds(1.0, p1->mutable_time_from_start());
  ASSERT_TRUE(PrependStartStatePrefixes(request, &path));
  ASSERT_EQ(path.points_size(), 3);
  EXPECT_DOUBLE_EQ(path.points(0).positions(0), 0.5);
  EXPECT_DOUBLE_EQ(GetTrajectoryPointTimeSeconds(path, 0), 0.0);
  EXPECT_NEAR(GetTrajectoryPointTimeSeconds(path, 1), 0.2, 1e-6);
  EXPECT_NEAR(GetTrajectoryPointTimeSeconds(path, 2), 1.2, 1e-6);
  // Calling again is idempotent.
  EXPECT_TRUE(PrependStartStatePrefixes(request, &path));
  EXPECT_EQ(path.points_size(), 3);
}

}  // namespace
}  // namespace planner
}  // namespace automanip
