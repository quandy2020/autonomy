/*
 * Copyright 2026 The Openbot Authors
 */

/**
 * @file start_path_adapter.hpp
 * @brief Pre-plan start-state path constraints adapter.
 */

#pragma once

#include "automanip/pipeline/planning_request_adapter.hpp"

namespace automanip {
namespace planner {

/**
 * @brief Pre-plan: project start_state onto joint + Cartesian path constraints.
 *
 * MoveIt's FixStartStatePathConstraints runs a nested planning request to the
 * path constraints when the start state is collision-free but violates them,
 * then plans the original request from the last waypoint of that prefix.
 * Automanip pre-plan adapters can only mutate the request, so this adapter
 * performs the same repair by projection: clamp joint constraints first, then
 * solve IK onto the Cartesian constraint region.
 *
 * On success the measured start state is recorded in
 * MotionPlanRequest::start_state_prefixes (like FixStartStateBounds and
 * FixStartStateCollision) and the projected state becomes the request start
 * state. Before recording the prefix, the straight joint-space edge from the
 * measured state to the projected state is sampled and checked against the
 * planning scene; continuous joints follow the shortest angular delta. When
 * projection fails, the projected state is in collision, or the connecting
 * edge is blocked, the request is left unchanged and the usual motion plan
 * runs, matching MoveIt's fallback.
 */
class FixStartStatePathConstraintsAdapter : public PlanningRequestAdapter {
 public:
  std::string GetName() const override {
    return "fix_start_state_path_constraints";
  }
  bool Adapt(MotionPlanRequest* request,
             ::automanip::proto::MotionPlanResponse* response) const override;
};

/**
 * @brief Pre-plan: reject a start that violates path constraints without
 * projecting (MoveIt CheckStartStatePathConstraints analogue).
 */
class CheckStartStatePathConstraintsAdapter : public PlanningRequestAdapter {
 public:
  std::string GetName() const override {
    return "check_start_state_path_constraints";
  }
  bool Adapt(MotionPlanRequest* request,
             ::automanip::proto::MotionPlanResponse* response) const override;
};

}  // namespace planner
}  // namespace automanip
