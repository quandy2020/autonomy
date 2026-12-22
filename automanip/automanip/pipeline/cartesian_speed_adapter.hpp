/*
 * Copyright 2026 The Openbot Authors
 */

/**
 * @file cartesian_speed_adapter.hpp
 * @brief Post-plan Cartesian speed limiter (MoveIt LimitMaxCartesianLinkSpeed).
 */

#pragma once

#include "automanip/pipeline/planning_request_adapter.hpp"

namespace automanip {
namespace planner {

/**
 * @brief Post-plan: uniformly stretch a timed trajectory so the named (or
 * tip) link stays under @c max_cartesian_speed.
 *
 * Plugin alias: "limit_max_cartesian_speed".
 */
class LimitMaxCartesianLinkSpeedAdapter : public PlanningRequestAdapter {
 public:
  std::string GetName() const override { return "limit_max_cartesian_speed"; }
  bool Adapt(MotionPlanRequest* request,
             ::automanip::proto::MotionPlanResponse* response) const override;
};

}  // namespace planner
}  // namespace automanip
