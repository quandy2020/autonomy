/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/pipeline/display_path_adapter.hpp"

#include "autolink/plugin_manager/plugin_manager.hpp"

namespace automanip {
namespace planner {

bool DisplayMotionPathAdapter::Adapt(
    MotionPlanRequest* request,
    ::automanip::proto::MotionPlanResponse* response) const {
  if (!request || !response || !response->success()) return true;
  if (request->display_planned_path &&
      response->trajectory().points_size() > 0) {
    request->display_planned_path(response->trajectory());
  }
  return true;
}

AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(DisplayMotionPathAdapter,
                                        PlanningRequestAdapter);

}  // namespace planner
}  // namespace automanip
