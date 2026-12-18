// Copyright 2026 The Openbot Authors
#pragma once

#include "automanip/pipeline/motion_plan_request.hpp"

namespace automanip {
namespace planner {

/** @brief Compute an untimed Cartesian path without loading a planner plugin.
 */
class CartesianInterpolator {
 public:
  /**
   * @param[in] request Base-frame goals, start, solver, model and planning
   * scene.
   * @return A geometric trajectory on success. Failure preserves the achieved
   * fraction for diagnostics and clears the incomplete trajectory.
   */
  static proto::MotionPlanResponse Compute(const MotionPlanRequest& request);
};

}  // namespace planner
}  // namespace automanip
