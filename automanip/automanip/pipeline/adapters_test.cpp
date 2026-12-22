/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/pipeline/stacked_constraints_adapter.hpp"
#include "automanip/pipeline/display_path_adapter.hpp"
#include "automanip/pipeline/workspace_bounds_adapter.hpp"
#include "automanip/pipeline/cartesian_speed_adapter.hpp"
#include "automanip/pipeline/constraint_frames_adapter.hpp"

#include "automanip/common/kinematics_interface.hpp"
#include "automanip/model/error_codes.hpp"
#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/model/pose_math.hpp"
#include "automanip/pipeline/planning_pipeline.hpp"
#include "automanip/plugin_ids.hpp"
#include "gtest/gtest.h"

namespace automanip {
namespace planner {
namespace {

using Path = automsgs::msgs::trajectory_msgs::JointTrajectory;

class SlideFk : public common::KinematicsInterface {
 public:
  bool Init(const std::string&, const std::string&, const std::string&) override {
    return true;
  }
  bool GetPositionFK(const automsgs::msgs::sensor_msgs::JointState& joints,
                     automsgs::msgs::geometry_msgs::Pose* tip) const override {
    if (!tip || joints.position_size() < 1) return false;
    *tip = model::IdentityPose();
    tip->mutable_position()->set_x(joints.position(0));
    return true;
  }
  ErrorCode GetPositionIK(const automsgs::msgs::geometry_msgs::Pose&,
                          const automsgs::msgs::sensor_msgs::JointState& seed,
                          const common::InverseKinematicsOptions&,
                          automsgs::msgs::sensor_msgs::JointState* solution)
      const override {
    if (!solution) return ErrorCode::FAILURE;
    *solution = seed;
    return ErrorCode::SUCCESS;
  }
};

TEST(FixWorkspaceBounds, FillsDefaultCubeWhenEmpty) {
  MotionPlanRequest request;
  proto::MotionPlanResponse response;
  response.set_success(true);
  FixWorkspaceBoundsAdapter adapter;
  ASSERT_TRUE(adapter.Adapt(&request, &response));
  EXPECT_DOUBLE_EQ(request.pb.workspace_parameters().min_corner().x(), -10.0);
  EXPECT_DOUBLE_EQ(request.pb.workspace_parameters().max_corner().z(), 10.0);
}

TEST(CheckWorkspaceBounds, RejectsEmptyWorkspace) {
  MotionPlanRequest request;
  proto::MotionPlanResponse response;
  response.set_success(true);
  EXPECT_FALSE(CheckWorkspaceBoundsAdapter().Adapt(&request, &response));
  EXPECT_FALSE(response.success());
  EXPECT_EQ(response.error_code(), ErrorCode::INVALID_GOAL_CONSTRAINTS);
}

TEST(FixWorkspaceBounds, LeavesUsableWorkspace) {
  MotionPlanRequest request;
  auto* ws = request.pb.mutable_workspace_parameters();
  ws->mutable_min_corner()->set_x(-1);
  ws->mutable_min_corner()->set_y(-2);
  ws->mutable_min_corner()->set_z(-3);
  ws->mutable_max_corner()->set_x(1);
  ws->mutable_max_corner()->set_y(2);
  ws->mutable_max_corner()->set_z(3);
  proto::MotionPlanResponse response;
  response.set_success(true);
  ASSERT_TRUE(FixWorkspaceBoundsAdapter().Adapt(&request, &response));
  EXPECT_DOUBLE_EQ(request.pb.workspace_parameters().min_corner().y(), -2);
}

TEST(ResolveConstraintFrames, RewritesAutolinkTfPose) {
  MotionPlanRequest request;
  request.pb.set_planning_frame("base_link");
  automsgs::msgs::geometry_msgs::Pose offset = model::IdentityPose();
  offset.mutable_position()->set_x(0.5);
  request.frame_poses["camera"] = offset;
  auto* constraint = request.pb.add_position_constraints();
  constraint->mutable_header()->set_frame_id("camera");
  constraint->mutable_target()->mutable_pose()->mutable_position()->set_x(0.1);
  proto::MotionPlanResponse response;
  response.set_success(true);
  ASSERT_TRUE(ResolveConstraintFramesAdapter().Adapt(&request, &response));
  EXPECT_EQ(request.pb.position_constraints(0).header().frame_id(), "base_link");
  EXPECT_NEAR(request.pb.position_constraints(0).target().pose().position().x(),
              0.6, 1e-9);
}

TEST(ResolveConstraintFrames, UnknownFrameFails) {
  MotionPlanRequest request;
  request.pb.set_planning_frame("base_link");
  auto* constraint = request.pb.add_position_constraints();
  constraint->mutable_header()->set_frame_id("missing");
  proto::MotionPlanResponse response;
  response.set_success(true);
  EXPECT_FALSE(ResolveConstraintFramesAdapter().Adapt(&request, &response));
  EXPECT_EQ(response.error_code(), ErrorCode::INVALID_GOAL_CONSTRAINTS);
}

TEST(CheckStackedConstraints, WarnsButSucceeds) {
  MotionPlanRequest request;
  auto* a = request.pb.add_position_constraints();
  a->set_link_name("tool0");
  auto* b = request.pb.add_position_constraints();
  b->set_link_name("tool0");
  proto::MotionPlanResponse response;
  response.set_success(true);
  EXPECT_TRUE(CheckForStackedConstraintsAdapter().Adapt(&request, &response));
  EXPECT_TRUE(response.success());
}

TEST(LimitMaxCartesianSpeed, StretchesTimedPath) {
  MotionPlanRequest request;
  request.kinematics = std::make_shared<SlideFk>();
  request.pb.set_max_cartesian_speed(0.5);
  proto::MotionPlanResponse response;
  response.set_success(true);
  auto* path = response.mutable_trajectory();
  path->add_joint_names("slide");
  automsgs::msgs::sensor_msgs::JointState a;
  SetJointState(&a, {"slide"}, {0.0});
  automsgs::msgs::sensor_msgs::JointState b;
  SetJointState(&b, {"slide"}, {1.0});
  AddTrajectoryPoint(path, a, 0.0);
  AddTrajectoryPoint(path, b, 1.0);
  ASSERT_TRUE(LimitMaxCartesianLinkSpeedAdapter().Adapt(&request, &response));
  ASSERT_TRUE(response.success());
  EXPECT_NEAR(GetTrajectoryPointTimeSeconds(response.trajectory(), 1), 2.0,
              1e-9);
}

TEST(DisplayMotionPath, InvokesAutolinkSink) {
  MotionPlanRequest request;
  int calls = 0;
  Path seen;
  request.display_planned_path = [&](const Path& path) {
    ++calls;
    seen = path;
  };
  proto::MotionPlanResponse response;
  response.set_success(true);
  response.mutable_trajectory()->add_joint_names("slide");
  automsgs::msgs::sensor_msgs::JointState a;
  SetJointState(&a, {"slide"}, {0.1});
  AddTrajectoryPoint(response.mutable_trajectory(), a, 0.0);
  ASSERT_TRUE(DisplayMotionPathAdapter().Adapt(&request, &response));
  EXPECT_EQ(calls, 1);
  EXPECT_EQ(seen.joint_names(0), "slide");
}

TEST(PlanningPipeline, DefaultChainLoadsMoveIt2Adapters) {
  RegisterManipulationPlugins();
  proto::ManipulationOptions options;
  PlanningPipeline pipeline;
  ASSERT_TRUE(pipeline.Init(options));
  EXPECT_EQ(pipeline.Id(), "manipulation");
}

TEST(PlanningPipeline, NamedPipelineIdFromOptions) {
  RegisterManipulationPlugins();
  proto::ManipulationOptions options;
  options.set_pipeline_id("ompl");
  options.add_adapters("validate_path");
  PlanningPipeline pipeline;
  ASSERT_TRUE(pipeline.Init(options));
  EXPECT_EQ(pipeline.Id(), "ompl");
}

}  // namespace
}  // namespace planner
}  // namespace automanip
