/*
 * Copyright 2026 The Openbot Authors
 */

/**
 * @file constraint_frames_adapter.hpp
 * @brief Pre-plan constraint-frame rewrite (MoveIt ResolveConstraintFrames).
 */

#pragma once

#include "automanip/pipeline/planning_request_adapter.hpp"

namespace automanip {
namespace planner {

/**
 * @brief Pre-plan: rewrite pose/orientation constraints into the planning
 * frame using Autolink @c frame_poses, then link FK (no ROS TF).
 *
 * Plugin alias: "resolve_constraint_frames".
 */
class ResolveConstraintFramesAdapter : public PlanningRequestAdapter {
 public:
  std::string GetName() const override { return "resolve_constraint_frames"; }
  bool Adapt(MotionPlanRequest* request,
             ::automanip::proto::MotionPlanResponse* response) const override;
};

}  // namespace planner
}  // namespace automanip
