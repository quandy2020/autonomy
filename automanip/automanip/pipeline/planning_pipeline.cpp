/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/pipeline/planning_pipeline.hpp"

#include "autonomy/common/logging.hpp"
#include "automanip/constraints/constraint_samplers.hpp"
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

  // Pre-adapters that mutate the request run with an empty response before
  // planning; others expect a successful plan.
  ::automanip::proto::MotionPlanResponse pre;
  pre.set_success(true);
  for (const auto& adapter : adapters_) {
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

  response = planner_->Plan(req);
  if (!response.success()) {
    response.clear_trajectory();
    return response;
  }

  bool scene_checked = false;
  bool constraints_checked = false;
  for (const auto& adapter : adapters_) {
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
    if (!scene_checked && req.scene && !req.scene->IsPathValidDense(path, 4)) {
      error = "Final trajectory in collision";
    } else if (!constraints_checked &&
               !constraints::SatisfiesPathConstraints(req, path)) {
      code = ErrorCode::GOAL_VIOLATES_PATH_CONSTRAINTS;
      error = "Final trajectory violates path constraints";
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
