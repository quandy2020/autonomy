/*
 * Copyright 2026 The Openbot Authors
 */

/**
 * @file display_path_adapter.hpp
 * @brief Post-plan path display (MoveIt DisplayMotionPath, Autolink sink).
 */

#pragma once

#include "automanip/pipeline/planning_request_adapter.hpp"

namespace automanip {
namespace planner {

/**
 * @brief Post-plan: copy the planned path to @c display_planned_path when
 * set. Never fails; missing sink is a no-op (no ROS RViz).
 *
 * Plugin alias: "display_motion_path".
 */
class DisplayMotionPathAdapter : public PlanningRequestAdapter {
 public:
  std::string GetName() const override { return "display_motion_path"; }
  bool Adapt(MotionPlanRequest* request,
             ::automanip::proto::MotionPlanResponse* response) const override;
};

}  // namespace planner
}  // namespace automanip
