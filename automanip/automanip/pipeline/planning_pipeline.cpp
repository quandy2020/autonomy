/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/pipeline/planning_pipeline.hpp"

#include <cmath>
#include <vector>

#include "autonomy/common/logging.hpp"
#include "automanip/constraints/constraint_samplers.hpp"
#include "automanip/model/continuous_joint_path.hpp"
#include "automanip/pipeline/check_path_constraints_adapter.hpp"
#include "automanip/pipeline/trajectory_validation.hpp"
#include "automanip/pipeline/validate_trajectory_path_adapter.hpp"
#include "automanip/plugin_ids.hpp"

namespace automanip {
namespace planner {
namespace {

const char* kDefaultAdapters[] = {
    "fix_start_state_bounds", "fix_start_state_path_constraints",
    "dense_sample", "time_parameterization", "validate_path",
    "check_constraints"};

bool IsPrePlanningAdapter(const std::string& name) {
  return name == "fix_start_state_bounds" ||
         name == "FixStartStateBoundsAdapter" ||
         name == "fix_start_state_path_constraints" ||
         name == "FixStartStatePathConstraintsAdapter";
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
  if (pb.start_state().position_size() && !matches(pb.start_state(), 0, 1e-6))
    return "Trajectory does not start at the planned joint state";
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

  MotionPlanRequest req = request;
  const auto stopped = [&] {
    if (!req.StopRequested()) return false;
    response.clear_trajectory();
    response.set_success(false);
    response.set_error_code(ErrorCode::PREEMPTED);
    response.set_error("Planning pipeline interrupted");
    return true;
  };

  // Pre-adapters that mutate the request run with an empty response before
  // planning; others expect a successful plan.
  ::automanip::proto::MotionPlanResponse pre;
  pre.set_success(true);
  for (const auto& adapter : adapters_) {
    if (stopped()) return response;
    if (IsPrePlanningAdapter(adapter->GetName())) {
      if (!adapter->Adapt(&req, &pre) || !pre.success()) {
        if (pre.success()) {
          pre.set_success(false);
          pre.set_error_code(ErrorCode::INVALID_MOTION_PLAN);
          pre.set_error("Preprocessing failed: " + adapter->GetName());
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
  response = planner_->Plan(req);
  if (stopped()) return response;
  if (!response.success()) {
    response.clear_trajectory();
    return response;
  }

  bool scene_checked = false;
  bool constraints_checked = false;
  for (const auto& adapter : adapters_) {
    if (stopped()) return response;
    if (IsPrePlanningAdapter(adapter->GetName())) {
      continue;
    }
    if (!adapter->Adapt(&req, &response) || !response.success()) {
      if (response.success()) {
        response.set_success(false);
        response.set_error_code(ErrorCode::INVALID_MOTION_PLAN);
        response.set_error("Postprocessing failed: " + adapter->GetName());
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
        !req.scene->IsPathValidDense(path, 4)) {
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
