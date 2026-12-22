/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/constraints/joint_goals.hpp"

#include "automanip/common/kinematics_interface.hpp"
#include "automanip/common/planner_interface.hpp"
#include "automanip/model/error_codes.hpp"
#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/model/pose_math.hpp"
#include "automanip/pipeline/planning_pipeline.hpp"
#include "gtest/gtest.h"

namespace automanip {
namespace constraints {
namespace {

using State = automsgs::msgs::sensor_msgs::JointState;

class SlideFk : public common::KinematicsInterface {
 public:
  bool Init(const std::string&, const std::string&, const std::string&) override {
    return true;
  }
  bool GetPositionFK(const State& joints,
                     automsgs::msgs::geometry_msgs::Pose* tip) const override {
    if (!tip || joints.position_size() < 1) return false;
    *tip = model::IdentityPose();
    tip->mutable_position()->set_x(joints.position(0));
    return true;
  }
  ErrorCode GetPositionIK(const automsgs::msgs::geometry_msgs::Pose& pose,
                          const State& seed, const common::InverseKinematicsOptions&,
                          State* solution) const override {
    if (!solution || seed.position_size() < 1) return ErrorCode::FAILURE;
    *solution = seed;
    solution->set_position(0, pose.position().x());
    return ErrorCode::SUCCESS;
  }
};

class SlidePlanner : public common::PlannerInterface {
 public:
  bool Init(const std::string&) override { return true; }
  proto::MotionPlanResponse Plan(
      const planner::MotionPlanRequest& request) override {
    proto::MotionPlanResponse result;
    State goal = request.pb.start_state();
    if (request.pb.goal_state().position_size()) {
      goal = request.pb.goal_state();
    } else if (request.pb.has_goal_pose()) {
      goal.set_position(0, request.pb.goal_pose().position().x());
    } else {
      result.set_error_code(ErrorCode::PLANNING_FAILED);
      return result;
    }
    if (goal.position(0) > 0.2) {
      result.set_error_code(ErrorCode::PLANNING_FAILED);
      result.set_error("blocked pose");
      return result;
    }
    result.set_success(true);
    result.set_error_code(ErrorCode::SUCCESS);
    auto* path = result.mutable_trajectory();
    path->add_joint_names(goal.name(0));
    AddTrajectoryPoint(path, request.pb.start_state(), 0);
    AddTrajectoryPoint(path, goal, 1);
    return result;
  }
};

TEST(PlanCartesianGoals, TriesNextPoseAlternative) {
  planner::PlanningPipeline pipeline;
  pipeline.SetPlanner(std::make_shared<SlidePlanner>());
  planner::MotionPlanRequest request;
  request.kinematics = std::make_shared<SlideFk>();
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0.0});
  auto blocked = request.pb.add_goal_constraints()->add_position_constraints();
  blocked->set_link_name("tool0");
  blocked->mutable_target()->mutable_pose()->mutable_position()->set_x(0.4);
  blocked->set_tolerance(0.001);
  auto* reachable = request.pb.add_goal_constraints()->add_position_constraints();
  reachable->set_link_name("tool0");
  reachable->mutable_target()->mutable_pose()->mutable_position()->set_x(0.1);
  reachable->set_tolerance(0.001);
  const auto result = pipeline.Plan(request);
  ASSERT_TRUE(result.success()) << result.error();
  ASSERT_GE(result.trajectory().points_size(), 2);
  EXPECT_NEAR(result.trajectory().points(result.trajectory().points_size() - 1)
                  .positions(0),
              0.1, 1e-9);
}

TEST(PlanGoalAlternatives, JointAfterFailedCartesian) {
  planner::PlanningPipeline pipeline;
  pipeline.SetPlanner(std::make_shared<SlidePlanner>());
  planner::MotionPlanRequest request;
  request.kinematics = std::make_shared<SlideFk>();
  SetJointState(request.pb.mutable_start_state(), {"slide"}, {0.0});
  auto* pose = request.pb.add_goal_constraints()->add_position_constraints();
  pose->set_link_name("tool0");
  pose->mutable_target()->mutable_pose()->mutable_position()->set_x(0.4);
  pose->set_tolerance(0.001);
  auto* joint = request.pb.add_goal_constraints()->add_joint_constraints();
  joint->set_joint_name("slide");
  joint->set_position(0.1);
  joint->set_tolerance_above(0.01);
  joint->set_tolerance_below(0.01);
  const auto result = pipeline.Plan(request);
  ASSERT_TRUE(result.success()) << result.error();
  EXPECT_NEAR(result.trajectory().points(result.trajectory().points_size() - 1)
                  .positions(0),
              0.1, 1e-9);
}

}  // namespace
}  // namespace constraints
}  // namespace automanip
