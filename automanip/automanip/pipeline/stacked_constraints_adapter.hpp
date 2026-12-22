/*
 * Copyright 2026 The Openbot Authors
 */

/**
 * @file stacked_constraints_adapter.hpp
 * @brief Pre-plan stacked-constraint warning (MoveIt CheckForStackedConstraints).
 */

#pragma once

#include "automanip/pipeline/planning_request_adapter.hpp"

namespace automanip {
namespace planner {

/**
 * @brief Pre-plan: warn when more than one position or orientation constraint
 * targets the same link in one constraint set. Does not fail the request.
 *
 * Plugin alias: "check_stacked_constraints".
 */
class CheckForStackedConstraintsAdapter : public PlanningRequestAdapter {
 public:
  std::string GetName() const override { return "check_stacked_constraints"; }
  bool Adapt(MotionPlanRequest* request,
             ::automanip::proto::MotionPlanResponse* response) const override;
};

}  // namespace planner
}  // namespace automanip
