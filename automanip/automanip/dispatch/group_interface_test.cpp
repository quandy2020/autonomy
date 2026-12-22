/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/dispatch/move_group_interface.hpp"

#include "automanip/model/error_codes.hpp"
#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/plugin_ids.hpp"
#include "gtest/gtest.h"

namespace automanip {
namespace dispatch {
namespace {

TEST(MoveGroupInterface, RememberedNamedTargetAndWorkspace) {
  MoveGroupInterface iface(nullptr);
  iface.SetGroup("arm");
  automsgs::msgs::sensor_msgs::JointState home;
  SetJointState(&home, {"joint1", "joint2"}, {0.1, -0.2});
  iface.RememberJointValues("home", home);
  ASSERT_TRUE(iface.SetNamedTarget("home"));
  const auto names = iface.GetNamedTargets();
  ASSERT_EQ(names.size(), 1u);
  EXPECT_EQ(names[0], "home");
  const auto values = iface.GetNamedTargetValues("home");
  EXPECT_DOUBLE_EQ(values.at("joint1"), 0.1);
  iface.ForgetJointValues("home");
  EXPECT_TRUE(iface.GetNamedTargetValues("home").empty());
  EXPECT_FALSE(iface.SetNamedTarget("missing"));
}

TEST(MoveGroupInterface, ScalingAndPoseHelpers) {
  MoveGroupInterface iface(nullptr);
  iface.SetMaxVelocityScalingFactor(1.5);
  iface.SetMaxAccelerationScalingFactor(0.25);
  iface.SetWorkspace(-1, -2, -3, 1, 2, 3);
  iface.SetPoseReferenceFrame("base_link");
  EXPECT_EQ(iface.GetPlanningFrame(), "base_link");
  EXPECT_TRUE(iface.SetPositionTarget(0.4, 0.0, 0.2));
  EXPECT_TRUE(iface.SetRPYTarget(0, 0, 1.57));
  iface.ClearPoseTargets();
  automsgs::msgs::moveit_msgs::Constraints path;
  path.add_joint_constraints()->set_joint_name("joint1");
  iface.SetPathConstraints(path);
  EXPECT_EQ(iface.GetPathConstraints().joint_constraints_size(), 1);
  iface.ClearPathConstraints();
  EXPECT_EQ(iface.GetPathConstraints().joint_constraints_size(), 0);
  EXPECT_DOUBLE_EQ(iface.GetMaxAccelerationScalingFactor(), 0.25);
  iface.SetGoalTolerance(0.02);
  EXPECT_DOUBLE_EQ(iface.GetGoalJointTolerance(), 0.02);
  iface.AllowReplanning(true);
  iface.SetReplanAttempts(3);
  automsgs::msgs::geometry_msgs::Pose pose;
  pose.mutable_position()->set_x(0.4);
  EXPECT_TRUE(iface.SetPoseTargets({pose}));
  EXPECT_DOUBLE_EQ(iface.GetPoseTarget().position().x(), 0.4);
  automsgs::msgs::geometry_msgs::Pose grip;
  grip.mutable_position()->set_x(0.1);
  iface.SetPoseTarget(grip, "gripper");
  EXPECT_DOUBLE_EQ(iface.GetPoseTarget("gripper").position().x(), 0.1);
  EXPECT_DOUBLE_EQ(iface.GetPoseTarget().position().x(), 0.4);
  automsgs::msgs::moveit_msgs::TrajectoryConstraints traj;
  traj.add_constraints()->set_name("knot0");
  iface.SetTrajectoryConstraints(traj);
  EXPECT_EQ(iface.GetTrajectoryConstraints().constraints_size(), 1);
  iface.ClearTrajectoryConstraints();
  EXPECT_EQ(iface.GetTrajectoryConstraints().constraints_size(), 0);
  iface.AllowLooking(true);
  iface.SetLookAroundAttempts(2);
  automsgs::msgs::geometry_msgs::Pose look;
  look.mutable_position()->set_x(0.2);
  iface.SetLookAroundPoses({look});
  iface.SetPlanningPipelineId("ompl");
  EXPECT_EQ(iface.GetPlanningPipelineId(), "ompl");
  iface.RememberPathConstraints("rail", path);
  ASSERT_TRUE(iface.SetPathConstraints("rail"));
  EXPECT_EQ(iface.GetPathConstraints().joint_constraints_size(), 1);
  EXPECT_EQ(iface.GetKnownConstraints().size(), 1u);
  iface.ForgetPathConstraints("rail");
  EXPECT_TRUE(iface.GetKnownConstraints().empty());
  EXPECT_FALSE(iface.SetPathConstraints("rail"));
  planner::PickPlaceRequest pick;
  EXPECT_EQ(iface.Pick(pick, 1.0), ErrorCode::FAILURE);
  EXPECT_FALSE(iface.SetJointValueTarget(std::vector<double>{0.1, 0.2}));
  const auto cartesian = iface.ComputeCartesianPath({pose}, 0.02, 0.0, false);
  EXPECT_FALSE(cartesian.success());
  const auto plan = iface.Plan();
  EXPECT_FALSE(plan.success());
}

TEST(MoveIt2Aliases, CheckAdaptersResolveToCheck) {
  EXPECT_EQ(ResolvePluginAlias("check_start_state_bounds"),
            "CheckStartStateBoundsAdapter");
  EXPECT_EQ(ResolvePluginAlias("check_start_state_collision"),
            "CheckStartStateCollisionAdapter");
  EXPECT_EQ(ResolvePluginAlias("check_start_state_path_constraints"),
            "CheckStartStatePathConstraintsAdapter");
  EXPECT_EQ(ResolvePluginAlias("check_workspace_bounds"),
            "CheckWorkspaceBoundsAdapter");
  EXPECT_EQ(ResolvePluginAlias("add_time_optimal_parameterization"),
            "ApplyTimeParameterizationAdapter");
  EXPECT_EQ(ResolvePluginAlias("validate_solution"),
            "ValidateTrajectoryPathAdapter");
  EXPECT_EQ(ResolvePluginAlias("add_ruckig_traj_smoothing"),
            "RuckigSmoothingAdapter");
  EXPECT_EQ(ResolvePluginAlias("multi_state_validation"),
            "StateValidationCapability");
  EXPECT_EQ(ResolvePluginAlias("kinematics"), "FkIkCapability");
  EXPECT_EQ(ResolvePluginAlias("cartesian_path"), "CartesianCapability");
}

}  // namespace
}  // namespace dispatch
}  // namespace automanip
