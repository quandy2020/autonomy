/*
 * Copyright 2026 The Openbot Authors
 */

/**
 * @file start_collision_adapter.hpp
 * @brief Pre-plan start-state collision repair adapter.
 */

#pragma once

#include "automanip/pipeline/planning_request_adapter.hpp"

namespace automanip {
namespace planner {

/**
 * @brief Pre-plan: jiggle a colliding start state into a valid configuration.
 *
 * Mirrors MoveIt FixStartStateCollision. When the start state is in collision,
 * random perturbations are sampled near the original configuration until a
 * collision-free state is found. Each joint is perturbed within
 * `jiggle_fraction` of its own motion extent (2*pi for continuous joints), so
 * a small joint is never displaced by the range of a larger one. The original
 * state is kept in
 * MotionPlanRequest::start_state_prefixes so the pipeline can prepend it to
 * the planned trajectory, preserving a continuous command from the measured
 * state.
 */
class FixStartStateCollisionAdapter : public PlanningRequestAdapter {
 public:
  std::string GetName() const override { return "fix_start_state_collision"; }
  bool Adapt(MotionPlanRequest* request,
             ::automanip::proto::MotionPlanResponse* response) const override;
};

/**
 * @brief Pre-plan: reject a colliding start without jiggling (MoveIt
 * CheckStartStateCollision).
 */
class CheckStartStateCollisionAdapter : public PlanningRequestAdapter {
 public:
  std::string GetName() const override { return "check_start_state_collision"; }
  bool Adapt(MotionPlanRequest* request,
             ::automanip::proto::MotionPlanResponse* response) const override;
};

}  // namespace planner
}  // namespace automanip
