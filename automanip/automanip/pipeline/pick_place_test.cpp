// Copyright 2026 The Openbot Authors
#include "automanip/pipeline/pick_place.hpp"

#include <cmath>
#include <filesystem>

#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/model/pose_math.hpp"
#include "automanip/motion/scene/collision_object_helpers.hpp"
#include "gtest/gtest.h"

namespace automanip {
namespace planner {
namespace {

class PickPlaceTest : public ::testing::Test {
 protected:
  void SetUp() override {
    auto tree = std::make_shared<model::LinkForwardKinematicsTree>();
    const auto urdf =
        std::filesystem::path(__FILE__).parent_path().parent_path() /
        "test_data" / "pick_place_gantry.urdf";
    ASSERT_TRUE(tree->LoadFromUrdfFile(urdf.string()));
    live.SetLinkTree(tree);
    automsgs::msgs::sensor_msgs::JointState state;
    SetJointState(&state, {"travel", "height", "yaw"}, {0, 0.4, 0});
    live.SetCurrentState(state);
    live.AddCollisionObject(scene::MakeSphereObject("part", 0.3, 0, 0.2, 0.02));
    live.SetAllowedCollision("carriage", "base", true);
    request.object_id = "part";
    request.yaw_samples = 2;
    request.object_to_tip = model::PoseFromRollPitchYawXyz(0, 0, 0, 0.03, 0, 0);
    request.place_pose = model::PoseFromRollPitchYawXyz(0, 0, 0, 0.7, 0, 0.2);
    request.motion.pb.set_planner_id("bolza");
    request.touch_links = {"wrist"};
  }

  // Exact inverse for the test gantry, independent of optional solver plugins.
  static proto::MotionPlanResponse Solve(const MotionPlanRequest& motion) {
    const auto& pose = motion.pb.goal_pose();
    const auto& q = pose.orientation();
    automsgs::msgs::sensor_msgs::JointState goal;
    SetJointState(&goal, {"travel", "height", "yaw"},
                  {pose.position().x(), pose.position().z(),
                   2 * std::atan2(q.z(), q.w())});
    proto::MotionPlanResponse result;
    result.set_success(true);
    result.set_error_code(ErrorCode::SUCCESS);
    AddTrajectoryPoint(result.mutable_trajectory(), motion.pb.start_state(), 0);
    AddTrajectoryPoint(result.mutable_trajectory(), goal, 3);
    return result;
  }
  scene::SimplePlanningScene live;
  PickPlaceRequest request;
  std::vector<TaskStage> stages;
};

TEST_F(PickPlaceTest, GripperPosturesControlAttachmentBoundaries) {
  request.yaw_samples = 1;
  request.motion.retime_for_effort_limits = true;
  request.motion.inverse_dynamics_feedforward = true;
  request.motion.payload_inertias["part"].set_m(0.5);
  auto& grip = request.gripper.emplace();
  SetJointState(&grip.open, {"finger"}, {0.04});
  SetJointState(&grip.closed, {"finger"}, {0.01});
  auto state = live.GetCurrentState();
  state.add_name("finger");
  state.add_position(0.02);
  live.SetCurrentState(state);
  ASSERT_EQ(BuildPickPlaceStages(request, live, "tool", &stages),
            ErrorCode::SUCCESS);
  ASSERT_EQ(stages.size(), 9u);
  int index = 0;
  auto solve = [&](const MotionPlanRequest& motion, const auto& branch) {
    const int step = index++;
    EXPECT_TRUE(motion.retime_for_effort_limits);
    // Only arm strokes inherit the arm feedforward command mode.
    EXPECT_EQ(motion.inverse_dynamics_feedforward,
              step != 0 && step != 3 && step != 7);
    EXPECT_EQ(motion.payload_inertias.count("part"), 1u);
    EXPECT_EQ(branch->GetAttachedObjects().size(),
              step >= 4 && step <= 7 ? 1u : 0u);
    EXPECT_EQ(branch->IsCollisionAllowed("part", "wrist"), step >= 2);
    const auto& start = motion.pb.start_state();
    EXPECT_EQ(start.position_size(), 4);
    if (step == 0 || step == 3 || step == 7) {
      EXPECT_EQ(motion.pb.group(), "gripper");
      EXPECT_EQ(motion.pb.planner_id(), "pilz_ptp");
      EXPECT_DOUBLE_EQ(motion.pb.goal_state().position(0),
                       step == 3 ? 0.01 : 0.04);
      proto::MotionPlanResponse response;
      response.set_success(true);
      response.set_error_code(ErrorCode::SUCCESS);
      AddTrajectoryPoint(response.mutable_trajectory(),
                         GroupPositions(start, {"finger"}), 0);
      AddTrajectoryPoint(response.mutable_trajectory(), motion.pb.goal_state(),
                         1);
      return response;
    }
    EXPECT_DOUBLE_EQ(GroupPositions(start, {"finger"}).position(0),
                     step >= 4 && step < 7 ? 0.01 : 0.04);
    auto arm = motion;
    *arm.pb.mutable_start_state() =
        GroupPositions(start, {"travel", "height", "yaw"});
    return Solve(arm);
  };
  const auto plan = PlanStages(stages, live, solve, 5);
  ASSERT_EQ(plan.code, ErrorCode::SUCCESS) << plan.error;
  EXPECT_EQ(index, 9);
  EXPECT_DOUBLE_EQ(plan.duration, 21);
  EXPECT_TRUE(live.GetAttachedObjects().empty());
  EXPECT_FALSE(live.IsCollisionAllowed("part", "wrist"));
  grip.closed.set_name(0, "wrong");
  EXPECT_EQ(BuildPickPlaceStages(request, live, "tool", &stages),
            ErrorCode::INVALID_GOAL_CONSTRAINTS);
  EXPECT_TRUE(stages.empty());
}

TEST_F(PickPlaceTest, TransferFailureRestartsWithOneConsistentGrasp) {
  ASSERT_EQ(BuildPickPlaceStages(request, live, "tool", &stages),
            ErrorCode::SUCCESS);
  ASSERT_EQ(stages.size(), 6u);
  for (const auto& stage : stages) ASSERT_EQ(stage.alternatives.size(), 2u);
  EXPECT_NEAR(stages[0].alternatives[0].pb.goal_pose().position().z(), 0.12,
              1e-9);
  EXPECT_NEAR(stages[2].alternatives[0].pb.goal_pose().position().z(), 0.30,
              1e-9);
  EXPECT_NEAR(stages[4].alternatives[1].pb.goal_pose().position().x(), 0.67,
              1e-9);
  auto solve = [](const MotionPlanRequest& motion, const auto& scene) {
    const auto& p = motion.pb.goal_pose().position();
    const bool transfer = p.x() > 0.5 && p.z() > 0.25;
    const bool approach = p.x() < 0.5 && p.z() < 0.15;
    EXPECT_EQ(motion.pb.planner_id(),
              (approach || transfer) ? "bolza" : "pilz_lin");
    EXPECT_TRUE(scene->IsCollisionAllowed("carriage", "base"));
    EXPECT_EQ(scene->IsCollisionAllowed("wrist", "part"), !approach);
    if (transfer) {
      EXPECT_EQ(scene->GetAttachedObjects().size(), 1u);
      if (p.x() > 0.7) return proto::MotionPlanResponse{};
    }
    if (p.x() > 0.5 && p.z() < 0.15)
      EXPECT_TRUE(scene->GetAttachedObjects().empty());
    return Solve(motion);
  };
  const auto result = PlanStages(stages, live, solve, 5);
  ASSERT_EQ(result.code, ErrorCode::SUCCESS) << result.error;
  EXPECT_EQ(result.choices, std::vector<std::size_t>(6, 1));
  EXPECT_EQ(result.attempts, 10u);
  EXPECT_DOUBLE_EQ(result.duration, 18);
  EXPECT_FALSE(live.IsCollisionAllowed("wrist", "part"));
  EXPECT_TRUE(live.GetAttachedObjects().empty());
  ASSERT_EQ(live.GetCollisionObjects().size(), 1u);
  EXPECT_DOUBLE_EQ(
      scene::GetObjectPose(live.GetCollisionObjects().front()).position().x(),
      0.3);
}

TEST_F(PickPlaceTest, RejectsWrongTipAndReleasedObjectEvenOnSolverSuccess) {
  request.yaw_samples = 1;
  ASSERT_EQ(BuildPickPlaceStages(request, live, "tool", &stages),
            ErrorCode::SUCCESS);
  const auto off_target = [](const MotionPlanRequest& motion, const auto&) {
    auto response = Solve(motion);
    response.mutable_trajectory()->mutable_points(1)->set_positions(0, 0.5);
    return response;
  };
  const auto missed = PlanStages(stages, live, off_target, 5);
  EXPECT_EQ(missed.code, ErrorCode::INVALID_MOTION_PLAN);
  EXPECT_EQ(missed.attempts, 1u);
  stages[4].release_pose->mutable_position()->set_x(0.8);
  const auto wrong_place = PlanStages(
      stages, live,
      [](const auto& motion, const auto&) { return Solve(motion); }, 5);
  EXPECT_EQ(wrong_place.code, ErrorCode::INVALID_MOTION_PLAN);
  EXPECT_EQ(wrong_place.attempts, 5u);
  EXPECT_TRUE(wrong_place.stages.empty());
}

TEST_F(PickPlaceTest, InvalidGeometryOrBindingNeverStartsPlanning) {
  request.touch_links = {"missing"};
  EXPECT_EQ(BuildPickPlaceStages(request, live, "tool", &stages),
            ErrorCode::INVALID_LINK_NAME);
  request.touch_links.clear();
  request.object_id = "absent";
  EXPECT_EQ(BuildPickPlaceStages(request, live, "tool", &stages),
            ErrorCode::INVALID_OBJECT_NAME);
  request.object_id = "part";
  ASSERT_EQ(BuildPickPlaceStages(request, live, "tool", &stages),
            ErrorCode::SUCCESS);
  stages[1].alternatives.pop_back();
  const auto result = PlanStages(
      stages, live,
      [](const auto& motion, const auto&) { return Solve(motion); }, 5);
  EXPECT_EQ(result.code, ErrorCode::INVALID_GOAL_CONSTRAINTS);
  EXPECT_EQ(result.attempts, 0u);
}

}  // namespace
}  // namespace planner
}  // namespace automanip
