/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/plugin_ids.hpp"

#include <mutex>
#include <unordered_map>

#include "automanip/dispatch/capability/capabilities.hpp"
#include "automanip/common/collision_interface.hpp"
#include "automanip/common/controller_interface.hpp"
#include "automanip/common/kinematics_interface.hpp"
#include "automanip/common/planner_interface.hpp"
#include "automanip/constraints/constraint_sampler_types.hpp"
#include "automanip/pipeline/adapters.hpp"

namespace automanip {
namespace {

const std::unordered_map<std::string, std::string>& AliasMap() {
  static const std::unordered_map<std::string, std::string> kAliases = {
      {"pilz_ptp", "PilzPtpPlanner"},
      {"cartesian", "CartesianPlanner"},
      {"pilz_lin", "PilzLinPlanner"},
      {"pilz_circ", "PilzCircPlanner"},
      {"pilz_sequence", "PilzSequencePlanner"},
      {"LIN", "PilzLinPlanner"},
      {"CIRC", "PilzCircPlanner"},
      {"PTP", "PilzPtpPlanner"},
      {"SEQUENCE", "PilzSequencePlanner"},
      {"chomp", "ChompPlanner"},
      {"stomp", "StompPlanner"},
#ifdef AUTOMANIP_HAS_BOLZA
      {"bolza", "BolzaPlanner"},
#endif
      {"ompl", "OmplInterfacePlanner"},
      {"ompl_interface", "OmplInterfacePlanner"},
      {"OmplPlanner", "OmplPlanner"},
      {"RRTConnect", "OmplInterfacePlanner"},
      {"RRT", "OmplInterfacePlanner"},
      {"RRTstar", "OmplInterfacePlanner"},
      {"PRM", "OmplInterfacePlanner"},
      {"PRMstar", "OmplInterfacePlanner"},
      {"LazyPRM", "OmplInterfacePlanner"},
      {"LazyPRMstar", "OmplInterfacePlanner"},
      {"KPIECE", "OmplInterfacePlanner"},
      {"BiTRRT", "OmplInterfacePlanner"},
      {"EST", "OmplInterfacePlanner"},
      {"bitrrt", "OmplInterfacePlanner"},
      {"est", "OmplInterfacePlanner"},
      {"stub", "NullKinematics"},
      {"null", "NullKinematics"},
      {"kdl", "KdlKinematics"},
      {"ikfast", "IkFastKinematics"},
      {"cached_kdl", "CachedKinematics"},
      {"trac_ik", "TracIkKinematics"},
      {"TracIkKinematics", "TracIkKinematics"},
      {"aabb", "AabbCollisionDetector"},
      {"fcl", "FclCollisionDetector"},
      {"simple", "LoggingTrajectoryController"},
      {"joint_trajectory", "JointTrajectoryController"},
      {"arm_controller", "JointTrajectoryController"},
      {"time_parameterization", "ApplyTimeParameterizationAdapter"},
      {"add_time_optimal_parameterization",
       "ApplyTimeParameterizationAdapter"},
      {"TimeParameterizeAdapter", "ApplyTimeParameterizationAdapter"},
      {"ApplyTimeParameterizationAdapter",
       "ApplyTimeParameterizationAdapter"},
      {"validate_path", "ValidateTrajectoryPathAdapter"},
      {"validate_solution", "ValidateTrajectoryPathAdapter"},
      {"ValidatePathAdapter", "ValidateTrajectoryPathAdapter"},
      {"ValidateTrajectoryPathAdapter", "ValidateTrajectoryPathAdapter"},
      {"dense_sample", "DensifyJointTrajectoryAdapter"},
      {"DenseSampleAdapter", "DensifyJointTrajectoryAdapter"},
      {"DensifyJointTrajectoryAdapter", "DensifyJointTrajectoryAdapter"},
      {"check_constraints", "CheckPathConstraintsAdapter"},
      {"CheckConstraintsAdapter", "CheckPathConstraintsAdapter"},
      {"CheckPathConstraintsAdapter", "CheckPathConstraintsAdapter"},
      {"fix_start_state_bounds", "FixStartStateBoundsAdapter"},
      {"check_start_state_bounds", "CheckStartStateBoundsAdapter"},
      {"CheckStartStateBoundsAdapter", "CheckStartStateBoundsAdapter"},
      {"fix_start_state_collision", "FixStartStateCollisionAdapter"},
      {"check_start_state_collision", "CheckStartStateCollisionAdapter"},
      {"CheckStartStateCollisionAdapter", "CheckStartStateCollisionAdapter"},
      {"FixStartStateCollisionAdapter", "FixStartStateCollisionAdapter"},
      {"fix_start_state_path_constraints",
       "FixStartStatePathConstraintsAdapter"},
      {"check_start_state_path_constraints",
       "CheckStartStatePathConstraintsAdapter"},
      {"CheckStartStatePathConstraintsAdapter",
       "CheckStartStatePathConstraintsAdapter"},
      {"resolve_constraint_frames", "ResolveConstraintFramesAdapter"},
      {"ResolveConstraintFramesAdapter", "ResolveConstraintFramesAdapter"},
      {"fix_workspace_bounds", "FixWorkspaceBoundsAdapter"},
      {"FixWorkspaceBoundsAdapter", "FixWorkspaceBoundsAdapter"},
      {"validate_workspace_bounds", "FixWorkspaceBoundsAdapter"},
      {"check_workspace_bounds", "CheckWorkspaceBoundsAdapter"},
      {"CheckWorkspaceBoundsAdapter", "CheckWorkspaceBoundsAdapter"},
      {"check_stacked_constraints", "CheckForStackedConstraintsAdapter"},
      {"CheckForStackedConstraintsAdapter",
       "CheckForStackedConstraintsAdapter"},
      {"limit_max_cartesian_speed", "LimitMaxCartesianLinkSpeedAdapter"},
      {"LimitMaxCartesianLinkSpeedAdapter",
       "LimitMaxCartesianLinkSpeedAdapter"},
      {"ruckig_smoothing", "RuckigSmoothingAdapter"},
      {"add_ruckig_traj_smoothing", "RuckigSmoothingAdapter"},
      {"RuckigSmoothingAdapter", "RuckigSmoothingAdapter"},
      {"display_motion_path", "DisplayMotionPathAdapter"},
      {"DisplayMotionPathAdapter", "DisplayMotionPathAdapter"},
      {"plan", "PlanCapability"},
      {"execute", "ExecuteCapability"},
      {"plan_and_execute", "PlanAndExecuteCapability"},
      {"cartesian_path", "CartesianCapability"},
      {"GetCartesianPath", "CartesianCapability"},
      {"fk_ik", "FkIkCapability"},
      {"kinematics", "FkIkCapability"},
      {"compute_fk", "FkIkCapability"},
      {"compute_ik", "FkIkCapability"},
      {"check_state_validity", "StateValidationCapability"},
      {"multi_state_validation", "StateValidationCapability"},
      {"get_planning_scene", "GetPlanningSceneCapability"},
      {"apply_planning_scene", "ApplyPlanningSceneCapability"},
      {"state_validation", "StateValidationCapability"},
      {"query_planners", "QueryPlannersCapability"},
      {"clear_octomap", "ClearOctomapCapability"},
      {"clear_scene", "ClearSceneCapability"},
      {"validate_trajectory", "ValidateTrajectoryCapability"},
      {"get_urdf", "GetUrdfCapability"},
      {"save_load_geometry", "SaveLoadGeometryCapability"},
      {"get_dynamics", "GetDynamicsCapability"},
  };
  return kAliases;
}

}  // namespace

std::string ResolvePluginAlias(const std::string& id) {
  // Named group configurations are resolved and validated by OmplInterface.
  const auto bracket = id.find('[');
  if (bracket != std::string::npos && bracket > 0 && id.back() == ']')
    return "OmplInterfacePlanner";
  const auto& aliases = AliasMap();
  const auto it = aliases.find(id);
  return it == aliases.end() ? id : it->second;
}

void RegisterManipulationPlugins() {
  static std::once_flag once;
  std::call_once(once, [] {
    auto* pm = autolink::plugin_manager::PluginManager::Instance();

    pm->RegisterInProcessClass<common::PlannerInterface>("PilzPtpPlanner");
    pm->RegisterInProcessClass<common::PlannerInterface>("CartesianPlanner");
    pm->RegisterInProcessClass<common::PlannerInterface>("PilzLinPlanner");
    pm->RegisterInProcessClass<common::PlannerInterface>("PilzCircPlanner");
    pm->RegisterInProcessClass<common::PlannerInterface>("PilzSequencePlanner");
    pm->RegisterInProcessClass<common::PlannerInterface>("ChompPlanner");
    pm->RegisterInProcessClass<common::PlannerInterface>("StompPlanner");
#ifdef AUTOMANIP_HAS_BOLZA
    pm->RegisterInProcessClass<common::PlannerInterface>("BolzaPlanner");
#endif
    pm->RegisterInProcessClass<common::PlannerInterface>("OmplPlanner");
    pm->RegisterInProcessClass<common::PlannerInterface>("OmplInterfacePlanner");

    pm->RegisterInProcessClass<common::KinematicsInterface>("NullKinematics");
    pm->RegisterInProcessClass<common::KinematicsInterface>("IkFastKinematics");
    pm->RegisterInProcessClass<common::KinematicsInterface>("CachedKinematics");
    pm->RegisterInProcessClass<common::KinematicsInterface>("TracIkKinematics");
#ifdef AUTOMANIP_HAS_KDL
    pm->RegisterInProcessClass<common::KinematicsInterface>("KdlKinematics");
#endif

    pm->RegisterInProcessClass<constraints::ConstraintSamplerAllocator>(
        "UnionConstraintSamplerAllocator");
    pm->RegisterInProcessClass<constraints::ConstraintSamplerAllocator>(
        "IkConstraintSamplerAllocator");
    pm->RegisterInProcessClass<constraints::ConstraintSamplerAllocator>(
        "JointConstraintSamplerAllocator");

    pm->RegisterInProcessClass<common::CollisionInterface>(
        "AabbCollisionDetector");
#ifdef AUTOMANIP_HAS_FCL
    pm->RegisterInProcessClass<common::CollisionInterface>(
        "FclCollisionDetector");
#endif

    pm->RegisterInProcessClass<common::ControllerInterface>(
        "LoggingTrajectoryController");
    pm->RegisterInProcessClass<common::ControllerInterface>(
        "JointTrajectoryController");

    pm->RegisterInProcessClass<planner::PlanningRequestAdapter>(
        "ApplyTimeParameterizationAdapter");
    pm->RegisterInProcessClass<planner::PlanningRequestAdapter>(
        "ValidateTrajectoryPathAdapter");
    pm->RegisterInProcessClass<planner::PlanningRequestAdapter>(
        "DensifyJointTrajectoryAdapter");
    pm->RegisterInProcessClass<planner::PlanningRequestAdapter>(
        "CheckPathConstraintsAdapter");
    pm->RegisterInProcessClass<planner::PlanningRequestAdapter>(
        "FixStartStateBoundsAdapter");
    pm->RegisterInProcessClass<planner::PlanningRequestAdapter>(
        "CheckStartStateBoundsAdapter");
    pm->RegisterInProcessClass<planner::PlanningRequestAdapter>(
        "FixStartStateCollisionAdapter");
    pm->RegisterInProcessClass<planner::PlanningRequestAdapter>(
        "CheckStartStateCollisionAdapter");
    pm->RegisterInProcessClass<planner::PlanningRequestAdapter>(
        "FixStartStatePathConstraintsAdapter");
    pm->RegisterInProcessClass<planner::PlanningRequestAdapter>(
        "CheckStartStatePathConstraintsAdapter");
    pm->RegisterInProcessClass<planner::PlanningRequestAdapter>(
        "ResolveConstraintFramesAdapter");
    pm->RegisterInProcessClass<planner::PlanningRequestAdapter>(
        "FixWorkspaceBoundsAdapter");
    pm->RegisterInProcessClass<planner::PlanningRequestAdapter>(
        "CheckWorkspaceBoundsAdapter");
    pm->RegisterInProcessClass<planner::PlanningRequestAdapter>(
        "CheckForStackedConstraintsAdapter");
    pm->RegisterInProcessClass<planner::PlanningRequestAdapter>(
        "LimitMaxCartesianLinkSpeedAdapter");
    pm->RegisterInProcessClass<planner::PlanningRequestAdapter>(
        "RuckigSmoothingAdapter");
    pm->RegisterInProcessClass<planner::PlanningRequestAdapter>(
        "DisplayMotionPathAdapter");

    pm->RegisterInProcessClass<dispatch::Capability>("PlanCapability");
    pm->RegisterInProcessClass<dispatch::Capability>("ExecuteCapability");
    pm->RegisterInProcessClass<dispatch::Capability>("PlanAndExecuteCapability");
    pm->RegisterInProcessClass<dispatch::Capability>("CartesianCapability");
    pm->RegisterInProcessClass<dispatch::Capability>("FkIkCapability");
    pm->RegisterInProcessClass<dispatch::Capability>(
        "GetPlanningSceneCapability");
    pm->RegisterInProcessClass<dispatch::Capability>(
        "ApplyPlanningSceneCapability");
    pm->RegisterInProcessClass<dispatch::Capability>("StateValidationCapability");
    pm->RegisterInProcessClass<dispatch::Capability>("QueryPlannersCapability");
    pm->RegisterInProcessClass<dispatch::Capability>("ClearOctomapCapability");
    pm->RegisterInProcessClass<dispatch::Capability>("ClearSceneCapability");
    pm->RegisterInProcessClass<dispatch::Capability>(
        "ValidateTrajectoryCapability");
    pm->RegisterInProcessClass<dispatch::Capability>("GetUrdfCapability");
    pm->RegisterInProcessClass<dispatch::Capability>(
        "SaveLoadGeometryCapability");
    pm->RegisterInProcessClass<dispatch::Capability>("GetDynamicsCapability");
  });
}

}  // namespace automanip
