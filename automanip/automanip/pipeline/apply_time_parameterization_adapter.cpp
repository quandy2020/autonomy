/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/pipeline/apply_time_parameterization_adapter.hpp"

#include <cmath>

#include "autolink/plugin_manager/plugin_manager.hpp"
#include "automanip/pipeline/time_parameterization.hpp"

namespace automanip {
namespace planner {

bool ApplyTimeParameterizationAdapter::Adapt(
    MotionPlanRequest* request, ::automanip::proto::MotionPlanResponse* response) const {
  if (!request || !response || !response->success()) {
    return true;
  }
  trajectory::TimeParameterizationOptions options;
  auto path = response->trajectory();
  auto fail = [response](const char* reason) {
    response->set_success(false);
    response->set_error_code(::automanip::proto::INVALID_MOTION_PLAN);
    response->set_error(reason);
    return false;
  };
  if (!trajectory::ResolveTimingOptions(*request, path, &options)) {
    return fail("Invalid joint limits or trajectory scaling factors");
  }
  // Keep a single continuous representation through both TOTG and Ruckig.
  // Only continuous joints may take the short arc across the wrap boundary.
  if (request->model) {
    for (const auto& joint : request->model->Joints()) {
      if (joint.type() != "continuous") continue;
      for (int j = 0; j < path.joint_names_size(); ++j) {
        if (path.joint_names(j) != joint.name()) continue;
        for (int i = 1; i < path.points_size(); ++i) {
          auto* point = path.mutable_points(i);
          if (point->positions_size() != path.joint_names_size()) {
            return fail("Invalid joint count during trajectory unwinding");
          }
          const double prev = path.points(i - 1).positions(j);
          const double delta = point->positions(j) - prev;
          if (std::abs(delta) > std::acos(-1.0)) {
            point->set_positions(j, prev + std::remainder(delta, 2 * std::acos(-1.0)));
          }
        }
      }
    }
  }
  if (!trajectory::ApplyTimeOptimalTrajectoryGeneration(&path, options)) {
    return fail("Time-optimal trajectory generation failed");
  }
  if (path.points_size() > 1) {
#ifdef AUTOMANIP_HAS_RUCKIG
    if (!trajectory::ApplyRuckigTrajectorySmoothing(&path, options)) {
      return fail("Ruckig could not smooth the trajectory within joint limits");
    }
#else
    // TOTG alone cannot certify explicitly configured jerk limits.
    if (options.max_jerk_vector_size() > 0) {
      return fail("Explicit joint jerk limits require the Ruckig backend");
    }
#endif
  }
  response->mutable_trajectory()->Swap(&path);
  return true;
}

AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(ApplyTimeParameterizationAdapter,
                                        PlanningRequestAdapter);

}  // namespace planner
}  // namespace automanip
