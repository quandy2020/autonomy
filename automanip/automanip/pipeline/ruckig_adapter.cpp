/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/pipeline/ruckig_adapter.hpp"

#include "autolink/plugin_manager/plugin_manager.hpp"
#include "automanip/model/continuous_joint_path.hpp"
#include "automanip/model/error_codes.hpp"
#include "automanip/pipeline/time_parameterization.hpp"

namespace automanip {
namespace planner {

bool RuckigSmoothingAdapter::Adapt(
    MotionPlanRequest* request,
    ::automanip::proto::MotionPlanResponse* response) const {
  if (!request || !response || !response->success()) return true;
  if (response->trajectory().points_size() < 2) return true;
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
  if (!model::UnwindPath(request->model.get(), &path)) {
    return fail("Invalid joint trajectory during unwinding");
  }
#ifdef AUTOMANIP_HAS_RUCKIG
  if (!trajectory::ApplyRuckigTrajectorySmoothing(&path, options)) {
    return fail("Ruckig could not smooth the trajectory within joint limits");
  }
#else
  if ((request->RequiresEffortCheck() || options.max_jerk_vector_size() > 0) &&
      !trajectory::ApplyQuinticTimeScaling(&path, *request)) {
    return fail("Quintic resampling failed for the requested jerk limits");
  }
#endif
  response->mutable_trajectory()->Swap(&path);
  return true;
}

AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(RuckigSmoothingAdapter,
                                        PlanningRequestAdapter);

}  // namespace planner
}  // namespace automanip
