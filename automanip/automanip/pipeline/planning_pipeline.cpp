/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/pipeline/planning_pipeline.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <vector>

#include "autonomy/common/logging.hpp"
#include "automanip/constraints/constraint_samplers.hpp"
#include "automanip/constraints/joint_goals.hpp"
#include "automanip/model/continuous_joint_path.hpp"
#include "automanip/pipeline/path_constraints_adapter.hpp"
#include "automanip/pipeline/start_state_prefix.hpp"
#include "automanip/pipeline/trajectory_validation.hpp"
#include "automanip/pipeline/validate_path_adapter.hpp"
#include "automanip/plugin_ids.hpp"

namespace automanip {
namespace planner {
namespace {

const char* kDefaultAdapters[] = {
    "resolve_constraint_frames", "fix_workspace_bounds",
    "check_stacked_constraints", "fix_start_state_bounds",
    "fix_start_state_collision", "fix_start_state_path_constraints",
    "dense_sample", "time_parameterization", "limit_max_cartesian_speed",
    "validate_path", "check_constraints", "display_motion_path"};

bool IsPrePlanningAdapter(const std::string& name) {
  return name == "resolve_constraint_frames" ||
         name == "ResolveConstraintFramesAdapter" ||
         name == "fix_workspace_bounds" ||
         name == "FixWorkspaceBoundsAdapter" ||
         name == "validate_workspace_bounds" ||
         name == "ValidateWorkspaceBoundsAdapter" ||
         name == "check_stacked_constraints" ||
         name == "CheckForStackedConstraintsAdapter" ||
         name == "fix_start_state_bounds" ||
         name == "FixStartStateBoundsAdapter" ||
         name == "check_start_state_bounds" ||
         name == "CheckStartStateBoundsAdapter" ||
         name == "fix_start_state_collision" ||
         name == "FixStartStateCollisionAdapter" ||
         name == "check_start_state_collision" ||
         name == "CheckStartStateCollisionAdapter" ||
         name == "fix_start_state_path_constraints" ||
         name == "FixStartStatePathConstraintsAdapter" ||
         name == "check_start_state_path_constraints" ||
         name == "CheckStartStatePathConstraintsAdapter" ||
         name == "check_workspace_bounds" ||
         name == "CheckWorkspaceBoundsAdapter";
}

// Validate the final samples after all trajectory-changing adapters. The
// trajectory order can differ from the request, especially for subgroups.
std::string CheckJointEndpoints(
    const MotionPlanRequest& request,
    const automsgs::msgs::trajectory_msgs::JointTrajectory& path) {
  const auto& pb = request.pb;
  const std::vector<std::string> names(path.joint_names().begin(),
                                       path.joint_names().end());
  const auto matches = [&](const auto& state, int index, double tolerance) {
    if (index < 0 || index >= path.points_size()) return false;
    const auto ordered =
        state.name_size() ? GroupPositions(state, names) : state;
    if (ordered.position_size() != path.joint_names_size()) return false;
    for (int j = 0; j < path.joint_names_size(); ++j) {
      const double q = path.points(index).positions(j);
      double target = ordered.position(j);
      if (model::IsContinuousJoint(request.model.get(), names[j]))
        target = model::NearestAngle(q, target);
      if (!std::isfinite(target) || std::abs(q - target) > tolerance)
        return false;
    }
    return true;
  };
  if (pb.start_state().position_size()) {
    const int prefix_count = StartStatePrefixPointCount(request, path);
    if (prefix_count > 0) {
      // Leading waypoints are the start states recorded by
      // FixStartStateBounds / FixStartStateCollision; the repaired planning
      // start follows them. Retiming may collapse the repaired start into the
      // last prefix when the offset is below min_joint_change.
      const bool repaired_follows =
          path.points_size() > prefix_count &&
          matches(pb.start_state(), prefix_count, 1e-6);
      const bool collapsed =
          !request.start_state_prefixes.empty() &&
          StatesMatchOn(pb.start_state(), request.start_state_prefixes.back(),
                        request.model.get(), 1e-3);
      if (!repaired_follows && !collapsed)
        return "Trajectory does not start at the planned joint state";
    } else if (!matches(pb.start_state(), 0, 1e-6)) {
      return "Trajectory does not start at the planned joint state";
    }
  }
  if (!pb.sequence_size() && !pb.cartesian_waypoints_size() &&
      !pb.has_goal_pose() && pb.goal_state().position_size()) {
    const double tolerance = pb.goal_joint_tolerance();
    if (!std::isfinite(tolerance) || tolerance < 0 ||
        pb.goal_state().position_size() != path.joint_names_size() ||
        !matches(pb.goal_state(), path.points_size() - 1,
                 tolerance > 0 ? tolerance : 1e-3))
      return "Trajectory does not reach the requested joint goal";
  }
  return {};
}

}  // namespace

bool PlanningPipeline::Init(const proto::ManipulationOptions& options) {
  options_ = options;
  id_ = options.pipeline_id().empty() ? "manipulation" : options.pipeline_id();
  adapters_.clear();
  RegisterManipulationPlugins();

  const auto load = [this](const std::string& name) {
    auto adapter = CreatePlugin<PlanningRequestAdapter>(name);
    if (!adapter) {
      AERROR << "PlanningPipeline: unknown adapter " << name;
      return false;
    }
    adapters_.push_back(std::move(adapter));
    return true;
  };

  if (options_.adapters_size() == 0) {
    for (const char* name : kDefaultAdapters) {
      if (!load(name)) return false;
    }
  } else {
    for (const auto& name : options_.adapters()) {
      if (!load(name)) return false;
    }
  }
  AINFO << "PlanningPipeline init group=" << options_.planning_group()
        << " planner=" << options_.planner_id()
        << " adapters=" << adapters_.size();
  return true;
}

void PlanningPipeline::SetPlanner(common::PlannerInterface::SharedPtr planner) {
  planner_ = std::move(planner);
}

void PlanningPipeline::AddAdapter(
    std::shared_ptr<PlanningRequestAdapter> adapter) {
  adapters_.push_back(std::move(adapter));
}

void PlanningPipeline::ClearAdapters() {
  adapters_.clear();
}

::automanip::proto::MotionPlanResponse PlanningPipeline::Plan(const MotionPlanRequest& request) {
  ::automanip::proto::MotionPlanResponse response;
  if (!planner_) {
    response.set_error("no planner");
    response.set_error_code(ErrorCode::FAILURE);
    return response;
  }

  if (request.pb.goal_constraints_size()) {
    bool cartesian = false;
    bool joints = false;
    for (const auto& goal : request.pb.goal_constraints()) {
      if (goal.position_constraints_size() ||
          goal.orientation_constraints_size()) {
        cartesian = true;
      }
      if (goal.joint_constraints_size() && !goal.position_constraints_size() &&
          !goal.orientation_constraints_size() &&
          !goal.visibility_constraints_size()) {
        joints = true;
      }
    }
    const auto solve = [this](const MotionPlanRequest& candidate) {
      return Plan(candidate);
    };
    if (cartesian && joints) {
      return constraints::PlanGoalAlternatives(request, solve);
    }
    return cartesian ? constraints::PlanCartesianGoals(request, solve)
                     : constraints::PlanJointGoals(request, solve);
  }

  const auto started = std::chrono::steady_clock::now();
  MotionPlanRequest req = request;
  const auto& stages = request.pb.trajectory_optimizers();
  const double budget = request.pb.planning_time();
  const auto fail = [](ErrorCode code, const std::string& message) {
    proto::MotionPlanResponse result;
    result.set_error_code(code);
    result.set_error(message);
    return result;
  };
  const auto remaining = [started, budget] {
    return budget - std::chrono::duration<double>(
                        std::chrono::steady_clock::now() - started)
                        .count();
  };
  const bool limited = !stages.empty() && budget > 0;
  // All stages, including planner worker threads, must observe the same first
  // stop reason even when the cancellation callback only fires once.
  std::shared_ptr<std::atomic<ErrorCode>> reason;
  if (limited || request.stop_requested) {
    reason = std::make_shared<std::atomic<ErrorCode>>(ErrorCode::SUCCESS);
    req.stop_requested = [cancel = request.stop_requested, remaining, limited,
                          reason] {
      if (reason->load() != ErrorCode::SUCCESS) return true;
      ErrorCode code = ErrorCode::SUCCESS;
      if (cancel && cancel())
        code = ErrorCode::PREEMPTED;
      else if (limited && remaining() <= 0)
        code = ErrorCode::TIMED_OUT;
      if (code != ErrorCode::SUCCESS) {
        auto expected = ErrorCode::SUCCESS;
        reason->compare_exchange_strong(expected, code);
      }
      return reason->load() != ErrorCode::SUCCESS;
    };
  }
  const auto stopped = [&] {
    if (!req.StopRequested()) return false;
    const auto code = reason ? reason->load() : ErrorCode::PREEMPTED;
    response = fail(code, code == ErrorCode::TIMED_OUT
                              ? "Trajectory optimization pipeline timed out"
                              : "Planning pipeline interrupted");
    return true;
  };

  std::vector<common::PlannerInterface::SharedPtr> optimizers;
  if (stopped()) return response;
  const auto primary = ResolvePluginAlias(req.pb.planner_id());
  if (req.pb.has_reference_trajectory() && !primary.empty() &&
      primary != "ChompPlanner" && primary != "StompPlanner")
    return fail(
        ErrorCode::INVALID_MOTION_PLAN,
        "The primary planner cannot consume an explicit optimizer seed");
  if (!stages.empty()) {
    if (!std::isfinite(budget) || budget < 0)
      return fail(ErrorCode::INVALID_GOAL_CONSTRAINTS, "Invalid planning time");
    if (req.pb.sequence_size() || req.pb.cartesian_waypoints_size() ||
        req.pb.has_goal_pose() || !req.pb.goal_state().position_size() ||
        primary == "CartesianPlanner" || primary == "PilzLinPlanner" ||
        primary == "PilzCircPlanner" || primary == "PilzSequencePlanner")
      return fail(ErrorCode::INVALID_GOAL_CONSTRAINTS,
                  "Trajectory optimization requires a joint-space path");
    for (const auto& id : stages) {
      if (stopped()) return response;
      const auto name = ResolvePluginAlias(id);
      if (name != "ChompPlanner" && name != "StompPlanner")
        return fail(ErrorCode::PLANNING_FAILED,
                    "Unknown trajectory optimizer: " + id);
      auto optimizer = CreatePlugin<common::PlannerInterface>(id);
      if (!optimizer || !optimizer->Init(id))
        return fail(ErrorCode::PLANNING_FAILED,
                    "Unavailable trajectory optimizer: " + id);
      optimizers.push_back(std::move(optimizer));
    }
    if (std::count_if(adapters_.begin(), adapters_.end(),
                      [](const auto& adapter) {
                        return adapter->GetName() == "time_parameterization";
                      }) != 1)
      return fail(ErrorCode::INVALID_MOTION_PLAN,
                  "Optimizer output requires exactly one time_parameterization "
                  "adapter");
    req.pb.clear_trajectory_optimizers();
  }

  // Pre-adapters that mutate the request run with an empty response before
  // planning; others expect a successful plan.
  ::automanip::proto::MotionPlanResponse pre;
  pre.set_success(true);
  for (const auto& adapter : adapters_) {
    if (stopped()) return response;
    if (IsPrePlanningAdapter(adapter->GetName())) {
      const bool adapted = adapter->Adapt(&req, &pre);
      if (stopped()) return response;
      if (!adapted || !pre.success()) {
        if (pre.success()) {
          pre.set_success(false);
          pre.set_error_code(ErrorCode::INVALID_MOTION_PLAN);
          pre.set_error("Preprocessing failed: " + adapter->GetName());
        } else if (pre.detail().empty()) {
          pre.set_detail("adapter=" + adapter->GetName());
        }
        pre.clear_trajectory();
        return pre;
      }
    }
  }

  std::string cerr;
  const ErrorCode ccode =
      constraints::EvaluateRequestConstraints(req, &cerr);
  if (ccode != ErrorCode::SUCCESS) {
    response.set_error_code(ccode);
    response.set_error(cerr);
    return response;
  }

  if (stopped()) return response;
  // Optimizing planners can consume their entire allowance. Reserve a share
  // for each subsequent solve and redistribute unused time at every handoff.
  if (limited)
    req.pb.set_planning_time(std::max(0.0, remaining()) /
                             (1.0 + stages.size()));
  response = planner_->Plan(req);
  if (stopped()) return response;
  if (!response.success()) {
    response.clear_trajectory();
    return response;
  }

  // Pass geometry directly between planners. Densification, retiming and
  // final validation must run on the last result, exactly once.
  for (int i = 0; i < stages.size(); ++i) {
    if (stopped()) return response;
    if (response.cartesian_fraction() != 0)
      return fail(ErrorCode::INVALID_MOTION_PLAN,
                  "Cannot refine a Cartesian result as a joint-space path");
    auto stage = req;
    stage.pb.set_planner_id(stages.Get(i));
    stage.pb.mutable_reference_trajectory()->Swap(
        response.mutable_trajectory());
    if (limited)
      stage.pb.set_planning_time(std::max(0.0, remaining()) /
                                 (stages.size() - i));
    response = optimizers[i]->Plan(stage);
    if (stopped()) return response;
    if (!response.success())
      return fail(response.error_code(),
                  stages.Get(i) + " failed: " + response.error());
  }

  // MoveIt FixStartStateBounds / FixStartStateCollision keep the start states
  // they replaced as leading waypoints ahead of the repaired planning start.
  // Prepending happens after planning/optimization and before post-adapters
  // so retiming and validation cover the whole trajectory.
  if (!req.start_state_prefixes.empty()) {
    if (!PrependStartStatePrefixes(req, response.mutable_trajectory())) {
      return fail(ErrorCode::INVALID_MOTION_PLAN,
                  "Cannot prepend the recorded start states");
    }
  }

  bool scene_checked = false;
  bool constraints_checked = false;
  for (const auto& adapter : adapters_) {
    if (stopped()) return response;
    if (IsPrePlanningAdapter(adapter->GetName())) {
      continue;
    }
    const bool adapted = adapter->Adapt(&req, &response);
    if (stopped()) return response;
    if (!adapted || !response.success()) {
      if (response.success()) {
        response.set_success(false);
        response.set_error_code(ErrorCode::INVALID_MOTION_PLAN);
        response.set_error("Postprocessing failed: " + adapter->GetName());
      } else if (response.detail().empty()) {
        response.set_detail("adapter=" + adapter->GetName());
      }
      response.clear_trajectory();
      return response;
    }
    // A subsequent postprocessor may move waypoints or introduce new ones.
    if (dynamic_cast<ValidateTrajectoryPathAdapter*>(adapter.get())) {
      scene_checked = true;
    } else if (dynamic_cast<CheckPathConstraintsAdapter*>(adapter.get())) {
      constraints_checked = true;
    } else {
      scene_checked = constraints_checked = false;
    }
  }
  const auto& path = response.trajectory();
  std::string error;
  ErrorCode code = ErrorCode::INVALID_MOTION_PLAN;
  if (response.cartesian_fraction() != 0 &&
      response.cartesian_fraction() != 1) {
    error = "Incomplete Cartesian trajectory";
  } else if (trajectory::ValidateTimedTrajectory(path, &req, &error)) {
    error = CheckJointEndpoints(req, path);
    if (error.empty() && !scene_checked && req.scene &&
        !req.scene->IsPathValidDense(WithoutStartStatePrefix(req, path), 4)) {
      error = "Final trajectory in collision";
    } else if (error.empty() && !constraints_checked &&
               !constraints::SatisfiesPathConstraints(req, path)) {
      code = ErrorCode::GOAL_VIOLATES_PATH_CONSTRAINTS;
      error = "Final trajectory violates path constraints";
    }
    if (error.empty() && req.RequiresEffortCheck()) {
      if (!trajectory::ApplyEffortLimits(response.mutable_trajectory(), req,
                                         &error) &&
          error.empty())
        error = "Effort validation failed";
    }
  }
  if (stopped()) return response;
  if (!error.empty()) {
    response.set_success(false);
    response.set_error_code(code);
    response.set_error(error);
    response.clear_trajectory();
  }
  return response;
}

}  // namespace planner
}  // namespace automanip
