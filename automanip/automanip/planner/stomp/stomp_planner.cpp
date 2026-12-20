/*
 * Copyright 2026 The Openbot Authors
 *
 * STOMP-style correlated-noise trajectory optimizer (industrial-lite).
 */

#include "automanip/planner/stomp/stomp_planner.hpp"

#include "autolink/plugin_manager/plugin_manager.hpp"
#include "automanip/utils/trajectory_optimize.hpp"
#include "automanip/planner/stomp/stomp_params.hpp"

namespace automanip {
namespace planner {

bool StompPlanner::Init(const std::string& planner_id) {
  planner_id_ = planner_id;
  return true;
}

::automanip::proto::MotionPlanResponse StompPlanner::Plan(const MotionPlanRequest& request) {
  StompParams params = DefaultStompParams();
  std::string error;
  if (!LoadStompParamsFromShare(&params, &error) && !error.empty()) {
    proto::MotionPlanResponse response;
    response.set_error_code(proto::FAILURE);
    response.set_error(error);
    return response;
  }
  return trajopt::PlanOptimized(request, params);
}

AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(StompPlanner, common::PlannerInterface);

}  // namespace planner
}  // namespace automanip
