// Copyright 2026 The Openbot Authors
#include "automanip/common/planner_interface.hpp"
#include "automanip/model/error_codes.hpp"
#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/model/simple_robot_model.hpp"
#include "automanip/pipeline/trajectory_validation.hpp"
#include "automanip/plugin_ids.hpp"
#include "gtest/gtest.h"

namespace automanip {
namespace {

TEST(BolzaPlanner, RejectsInfeasibleEndpointsBeforeSoftConstraintOptimization) {
  class LimitedAxis : public model::SimpleRobotModel {
   public:
    const model::JointLimits* GetJointLimits(
        const std::string&) const override {
      return &limits;
    }
    model::JointLimits limits;
  };
  auto axis = std::make_shared<LimitedAxis>();
  axis->limits.set_has_position_limits(true);
  axis->limits.set_min_position(-0.2);
  axis->limits.set_max_position(0.2);
  planner::MotionPlanRequest request;
  request.model = axis;
  SetJointState(request.pb.mutable_start_state(), {"axis"}, {0});
  SetJointState(request.pb.mutable_goal_state(), {"axis"}, {0.3});
  auto plugin = CreatePlugin<common::PlannerInterface>("bolza");
  ASSERT_NE(plugin, nullptr);
  ASSERT_TRUE(plugin->Init("bolza"));
  EXPECT_EQ(plugin->Plan(request).error_code(),
            ErrorCode::INVALID_GOAL_CONSTRAINTS);
  request.pb.mutable_start_state()->set_position(0, -0.3);
  request.pb.mutable_goal_state()->set_position(0, 0);
  EXPECT_EQ(plugin->Plan(request).error_code(), ErrorCode::INVALID_ROBOT_STATE);
}

TEST(BolzaPlanner, ProducesTimedJointPathAndRejectsMismatchedGoal) {
  RegisterManipulationPlugins();
  auto plugin = CreatePlugin<common::PlannerInterface>("bolza");
  ASSERT_NE(plugin, nullptr);
  ASSERT_TRUE(plugin->Init("bolza"));
  planner::MotionPlanRequest request;
  SetJointState(request.pb.mutable_start_state(), {"axis"}, {0});
  SetJointState(request.pb.mutable_goal_state(), {"axis"}, {0.2});
  const auto result = plugin->Plan(request);
  ASSERT_TRUE(result.success()) << result.error();
  const auto& path = result.trajectory();
  ASSERT_TRUE(trajectory::ValidateTimedTrajectory(path));
  ASSERT_GE(path.points_size(), 2);
  EXPECT_NEAR(path.points(0).positions(0), 0, 1e-8);
  EXPECT_NEAR(path.points(path.points_size() - 1).positions(0), 0.2, 1e-8);
  EXPECT_GT(GetTrajectoryPointTimeSeconds(path, path.points_size() - 1), 0);
  request.pb.mutable_goal_state()->set_name(0, "other");
  EXPECT_EQ(plugin->Plan(request).error_code(), ErrorCode::INVALID_ROBOT_STATE);
}

}  // namespace
}  // namespace automanip
