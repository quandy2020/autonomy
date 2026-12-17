/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/pipeline/planning_pipeline.hpp"

#include "autonomy/common/logging.hpp"
#include "automanip/constraints/constraint_samplers.hpp"
#include "automanip/model/joint_state_utilities.hpp"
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
      if (!adapter->Adapt(&req, &pre)) {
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
    return response;
  }

  for (const auto& adapter : adapters_) {
    if (IsPrePlanningAdapter(adapter->GetName())) {
      continue;
    }
    if (!adapter->Adapt(&req, &response)) {
      if (response.success()) {
        response.set_success(false);
        response.set_error_code(ErrorCode::INVALID_MOTION_PLAN);
        response.set_error("Postprocessing failed: " + adapter->GetName());
      }
      response.clear_trajectory();
      return response;
    }
  }
  if (response.cartesian_fraction() > 0.0) {
    const auto& path = response.trajectory();
    bool valid = response.cartesian_fraction() == 1.0 && path.points_size() > 0;
    for (int i = 1; valid && i < path.points_size(); ++i) {
      valid = GetTrajectoryPointTimeSeconds(path, i) >
              GetTrajectoryPointTimeSeconds(path, i - 1);
    }
    if (!valid) {
      response.set_success(false);
      response.set_error_code(ErrorCode::INVALID_MOTION_PLAN);
      response.set_error("Incomplete or untimed Cartesian trajectory");
      response.clear_trajectory();
    }
  }
  return response;
}

}  // namespace planner
}  // namespace automanip
