/*
 * Copyright 2026 The Openbot Authors
 */

/**
 * @file start_bounds_adapter.hpp
 * @brief Pre-plan start-state joint bounds adapter.
 */

#pragma once

#include "automanip/pipeline/planning_request_adapter.hpp"

namespace automanip {
namespace planner {

/**
 * @brief Pre-plan: keep the start state within joint bounds (MoveIt
 * FixStartStateBounds).
 *
 * Continuous joints are wrapped into [-pi, pi]. Bounded joints that are
 * outside their limits by at most start_state_max_bounds_error are clamped
 * into range and the pre-clamp state is recorded in
 * MotionPlanRequest::start_state_prefixes so the pipeline can prepend it to
 * the planned trajectory. Joints outside by a larger margin are left
 * untouched so planning fails on the invalid start state.
 */
class FixStartStateBoundsAdapter : public PlanningRequestAdapter {
 public:
  std::string GetName() const override { return "fix_start_state_bounds"; }
  bool Adapt(MotionPlanRequest* request,
             ::automanip::proto::MotionPlanResponse* response) const override;
};

/**
 * @brief Pre-plan: reject an out-of-bounds start without clamping (MoveIt
 * CheckStartStateBounds with fix_start_state=false).
 */
class CheckStartStateBoundsAdapter : public PlanningRequestAdapter {
 public:
  std::string GetName() const override { return "check_start_state_bounds"; }
  bool Adapt(MotionPlanRequest* request,
             ::automanip::proto::MotionPlanResponse* response) const override;
};

}  // namespace planner
}  // namespace automanip
