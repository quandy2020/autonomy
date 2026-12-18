// Copyright 2026 The Openbot Authors
#include "automanip/planner/cartesian/cartesian_planner.hpp"

#include "automanip/planner/cartesian/cartesian_interpolator.hpp"

namespace automanip {
namespace planner {

proto::MotionPlanResponse CartesianPlanner::Plan(
    const MotionPlanRequest& request) {
  return CartesianInterpolator::Compute(request);
}

}  // namespace planner
}  // namespace automanip
