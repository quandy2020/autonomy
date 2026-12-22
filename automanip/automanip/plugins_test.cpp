/*
 * Copyright 2026 The Openbot Authors
 */

#include "gtest/gtest.h"

#include "automanip/common/collision_interface.hpp"
#include "automanip/common/kinematics_interface.hpp"
#include "automanip/common/planner_interface.hpp"
#include "automanip/pipeline/adapters.hpp"
#include "automanip/plugin_ids.hpp"
#include "automanip/dispatch/capability/capabilities.hpp"

namespace automanip {
namespace {

TEST(PluginsTest, RegistersDefaultPlanners) {
  RegisterManipulationPlugins();
  auto planner = CreatePlugin<common::PlannerInterface>("pilz_ptp");
  ASSERT_NE(planner, nullptr);
  EXPECT_TRUE(planner->Init("pilz_ptp"));

  EXPECT_NE(CreatePlugin<common::PlannerInterface>("cartesian"), nullptr);
  EXPECT_NE(CreatePlugin<common::PlannerInterface>("chomp"), nullptr);
  EXPECT_NE(CreatePlugin<common::PlannerInterface>("stomp"), nullptr);
  EXPECT_NE(CreatePlugin<common::PlannerInterface>("ompl"), nullptr);
  EXPECT_NE(CreatePlugin<common::PlannerInterface>("pilz_sequence"), nullptr);
  EXPECT_NE(CreatePlugin<common::CollisionInterface>("aabb"), nullptr);
  EXPECT_NE(CreatePlugin<common::KinematicsInterface>("stub"), nullptr);
}

TEST(PluginsTest, ResolveAliasAndClassName) {
  EXPECT_EQ(ResolvePluginAlias("ompl"), "OmplInterfacePlanner");
  EXPECT_EQ(ResolvePluginAlias("chomp"), "ChompPlanner");
  EXPECT_EQ(ResolvePluginAlias("stomp"), "StompPlanner");
  EXPECT_EQ(ResolvePluginAlias("OmplPlanner"), "OmplPlanner");
  EXPECT_EQ(ResolvePluginAlias("ompl_interface"), "OmplInterfacePlanner");
  EXPECT_EQ(ResolvePluginAlias("trac_ik"), "TracIkKinematics");
  EXPECT_EQ(ResolvePluginAlias("arm_controller"),
            "JointTrajectoryController");
  EXPECT_EQ(ResolvePluginAlias("check_constraints"),
            "CheckPathConstraintsAdapter");
  EXPECT_EQ(ResolvePluginAlias("fix_start_state_bounds"),
            "FixStartStateBoundsAdapter");
  EXPECT_EQ(ResolvePluginAlias("check_start_state_bounds"),
            "CheckStartStateBoundsAdapter");
  EXPECT_EQ(ResolvePluginAlias("fix_start_state_collision"),
            "FixStartStateCollisionAdapter");
  EXPECT_EQ(ResolvePluginAlias("fix_start_state_path_constraints"),
            "FixStartStatePathConstraintsAdapter");
  EXPECT_EQ(ResolvePluginAlias("resolve_constraint_frames"),
            "ResolveConstraintFramesAdapter");
  EXPECT_EQ(ResolvePluginAlias("fix_workspace_bounds"),
            "FixWorkspaceBoundsAdapter");
  EXPECT_EQ(ResolvePluginAlias("validate_workspace_bounds"),
            "FixWorkspaceBoundsAdapter");
  EXPECT_EQ(ResolvePluginAlias("check_stacked_constraints"),
            "CheckForStackedConstraintsAdapter");
  EXPECT_EQ(ResolvePluginAlias("limit_max_cartesian_speed"),
            "LimitMaxCartesianLinkSpeedAdapter");
  EXPECT_EQ(ResolvePluginAlias("display_motion_path"),
            "DisplayMotionPathAdapter");
  EXPECT_EQ(ResolvePluginAlias("ruckig_smoothing"), "RuckigSmoothingAdapter");
  EXPECT_EQ(ResolvePluginAlias("time_parameterization"),
            "ApplyTimeParameterizationAdapter");
  EXPECT_EQ(ResolvePluginAlias("TimeParameterizeAdapter"),
            "ApplyTimeParameterizationAdapter");
}

TEST(PluginsTest, CreateAdapters) {
  RegisterManipulationPlugins();
  // Alias "time_parameterization" → ApplyTimeParameterizationAdapter.
  auto time_param = CreatePlugin<planner::PlanningRequestAdapter>(
      "time_parameterization");
  ASSERT_NE(time_param, nullptr);
  EXPECT_EQ(time_param->GetName(), "time_parameterization");
  EXPECT_NE(CreatePlugin<planner::PlanningRequestAdapter>(
                "ApplyTimeParameterizationAdapter"),
            nullptr);
  EXPECT_NE(
      CreatePlugin<planner::PlanningRequestAdapter>("check_constraints"),
      nullptr);
  EXPECT_NE(CreatePlugin<planner::PlanningRequestAdapter>(
                "check_start_state_bounds"),
            nullptr);
  EXPECT_NE(CreatePlugin<planner::PlanningRequestAdapter>(
                "fix_start_state_collision"),
            nullptr);
  EXPECT_NE(CreatePlugin<planner::PlanningRequestAdapter>(
                "check_start_state_collision"),
            nullptr);
  EXPECT_NE(CreatePlugin<planner::PlanningRequestAdapter>(
                "fix_start_state_path_constraints"),
            nullptr);
  EXPECT_NE(CreatePlugin<planner::PlanningRequestAdapter>(
                "resolve_constraint_frames"),
            nullptr);
  EXPECT_NE(
      CreatePlugin<planner::PlanningRequestAdapter>("fix_workspace_bounds"),
      nullptr);
  EXPECT_NE(CreatePlugin<planner::PlanningRequestAdapter>(
                "check_stacked_constraints"),
            nullptr);
  EXPECT_NE(CreatePlugin<planner::PlanningRequestAdapter>(
                "limit_max_cartesian_speed"),
            nullptr);
  EXPECT_NE(
      CreatePlugin<planner::PlanningRequestAdapter>("display_motion_path"),
      nullptr);
}

TEST(PluginsTest, CreateCapabilities) {
  RegisterManipulationPlugins();
  EXPECT_NE(CreatePlugin<dispatch::Capability>("plan"), nullptr);
  EXPECT_NE(CreatePlugin<dispatch::Capability>("cartesian_path"), nullptr);
  EXPECT_NE(CreatePlugin<dispatch::Capability>("state_validation"), nullptr);
  EXPECT_NE(CreatePlugin<dispatch::Capability>("query_planners"), nullptr);
  EXPECT_NE(CreatePlugin<dispatch::Capability>("clear_octomap"), nullptr);
  EXPECT_NE(CreatePlugin<dispatch::Capability>("clear_scene"), nullptr);
  EXPECT_NE(CreatePlugin<dispatch::Capability>("validate_trajectory"), nullptr);
  EXPECT_NE(CreatePlugin<dispatch::Capability>("get_urdf"), nullptr);
  EXPECT_NE(CreatePlugin<dispatch::Capability>("save_load_geometry"), nullptr);
}

}  // namespace
}  // namespace automanip
