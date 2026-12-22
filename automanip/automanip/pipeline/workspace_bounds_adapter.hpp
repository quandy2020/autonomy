/*
 * Copyright 2026 The Openbot Authors
 */

/**
 * @file workspace_bounds_adapter.hpp
 * @brief Pre-plan workspace AABB adapter (MoveIt FixWorkspaceBounds).
 */

#pragma once

#include "automanip/pipeline/planning_request_adapter.hpp"

namespace automanip {
namespace planner {

/**
 * @brief Pre-plan: fill a default cubic workspace when the request AABB is
 * empty or has near-zero volume (MoveIt FixWorkspaceBounds /
 * ValidateWorkspaceBounds).
 *
 * Plugin aliases: "fix_workspace_bounds", "validate_workspace_bounds".
 */
class FixWorkspaceBoundsAdapter : public PlanningRequestAdapter {
 public:
  std::string GetName() const override { return "fix_workspace_bounds"; }
  bool Adapt(MotionPlanRequest* request,
             ::automanip::proto::MotionPlanResponse* response) const override;
};

/**
 * @brief Pre-plan: reject an empty or degenerate workspace AABB without
 * filling a default cube.
 */
class CheckWorkspaceBoundsAdapter : public PlanningRequestAdapter {
 public:
  std::string GetName() const override { return "check_workspace_bounds"; }
  bool Adapt(MotionPlanRequest* request,
             ::automanip::proto::MotionPlanResponse* response) const override;
};

}  // namespace planner
}  // namespace automanip
