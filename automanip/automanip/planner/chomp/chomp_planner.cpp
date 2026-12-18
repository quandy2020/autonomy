/*
 * Copyright 2026 The Openbot Authors
 *
 * CHOMP-style covariant gradient trajectory optimizer (industrial-lite).
 */

#include "automanip/planner/chomp/chomp_planner.hpp"

#include "autolink/plugin_manager/plugin_manager.hpp"
#include "automanip/planner/chomp/chomp_params.hpp"
#include "automanip/utils/trajectory_optimize.hpp"

namespace automanip {
namespace planner {

bool ChompPlanner::Init(const std::string& planner_id) {
  planner_id_ = planner_id;
  return true;
}

::automanip::proto::MotionPlanResponse ChompPlanner::Plan(const MotionPlanRequest& request) {
  ChompParams params = DefaultChompParams();
  LoadChompParamsFromShare(&params);
  return trajopt::PlanOptimized(request, params);
}

AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(ChompPlanner, common::PlannerInterface);

}  // namespace planner
}  // namespace automanip
