/*
 * Copyright 2026 The Openbot Authors
 */

/**
 * @file ruckig_adapter.hpp
 * @brief Post-plan Ruckig smoother (MoveIt AddRuckigTrajectorySmoothing).
 */

#pragma once

#include "automanip/pipeline/planning_request_adapter.hpp"

namespace automanip {
namespace planner {

/**
 * @brief Post-plan: jerk-limited smoothing. Optional; the default
 * time_parameterization adapter already runs Ruckig when compiled in.
 *
 * Plugin alias: "ruckig_smoothing".
 */
class RuckigSmoothingAdapter : public PlanningRequestAdapter {
 public:
  std::string GetName() const override { return "ruckig_smoothing"; }
  bool Adapt(MotionPlanRequest* request,
             ::automanip::proto::MotionPlanResponse* response) const override;
};

}  // namespace planner
}  // namespace automanip
