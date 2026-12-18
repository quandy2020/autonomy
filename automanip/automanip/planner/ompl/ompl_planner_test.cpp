/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/planner/ompl/ompl_planner.hpp"

#include <cmath>

#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/motion/scene/simple_planning_scene.hpp"
#include "gtest/gtest.h"

namespace automanip {
namespace planner {
namespace {

TEST(OmplPlannerTest, PlansJointSpace) {
  OmplPlanner planner;
  ASSERT_TRUE(planner.Init("ompl"));

  MotionPlanRequest req;
  SetJointState(req.pb.mutable_start_state(), {"j1", "j2"}, {0.0, 0.0});
  SetJointState(req.pb.mutable_goal_state(), {"j2", "j1"}, {-0.3, 0.4});
  req.pb.set_planning_time(1.0);
  req.scene = std::make_shared<scene::SimplePlanningScene>();

  const auto resp = planner.Plan(req);
  ASSERT_TRUE(resp.success()) << resp.error();
  ASSERT_GE(resp.trajectory().points_size(), 2);
  const auto& last =
      resp.trajectory().points(resp.trajectory().points_size() - 1);
  EXPECT_NEAR(last.positions(0), 0.4, req.pb.goal_joint_tolerance());
  EXPECT_NEAR(last.positions(1), -0.3, req.pb.goal_joint_tolerance());
}

TEST(OmplPlannerTest, ValidStartInsideConstraintBandIsNotTheGoal) {
  OmplPlanner planner;
  ASSERT_TRUE(planner.Init("RRTConnect"));
  MotionPlanRequest req;
  SetJointState(req.pb.mutable_start_state(), {"j1", "j2"}, {0, 0});
  SetJointState(req.pb.mutable_goal_state(), {"j1", "j2"}, {0.5, 0});
  req.pb.set_max_attempts(1);
  auto* band = req.pb.add_joint_constraints();
  band->set_joint_name("j1");
  band->set_tolerance_above(1);
  band->set_tolerance_below(1);
  req.scene = std::make_shared<scene::SimplePlanningScene>();
  const auto result = planner.Plan(req);
  ASSERT_TRUE(result.success()) << result.error();
  const auto& path = result.trajectory();
  ASSERT_GT(path.points_size(), 1);
  EXPECT_NEAR(path.points(path.points_size() - 1).positions(0), 0.5,
              req.pb.goal_joint_tolerance());
}

TEST(OmplPlannerTest, DisconnectedGoalCannotReturnAnApproximatePath) {
  class Barrier : public scene::SimplePlanningScene {
   public:
    bool IsStateValid(
        const automsgs::msgs::sensor_msgs::JointState& q) const override {
      return std::abs(q.position(0)) > 0.25;
    }
  };
  OmplPlanner planner;
  ASSERT_TRUE(planner.Init("RRTConnect"));
  MotionPlanRequest req;
  SetJointState(req.pb.mutable_start_state(), {"j1", "j2"}, {-1, 0});
  SetJointState(req.pb.mutable_goal_state(), {"j1", "j2"}, {1, 0});
  req.pb.set_max_attempts(1);
  req.pb.set_planning_time(0.05);
  req.scene = std::make_shared<Barrier>();
  const auto result = planner.Plan(req);
  EXPECT_FALSE(result.success());
  EXPECT_FALSE(result.has_trajectory());
}

}  // namespace
}  // namespace planner
}  // namespace automanip
