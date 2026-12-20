// Copyright 2026 The Openbot Authors
#pragma once

#include <functional>

#include "automanip/pipeline/motion_plan_request.hpp"

namespace automanip::constraints {

// Resolve endpoint-only alternatives against the named group start. The
// callback receives a concrete joint goal and no unresolved alternatives.
proto::MotionPlanResponse PlanJointGoals(
    const planner::MotionPlanRequest& request,
    const std::function<
        proto::MotionPlanResponse(const planner::MotionPlanRequest&)>& solve);

}  // namespace automanip::constraints
