// Copyright 2026 The Openbot Authors
#pragma once

#include "automanip/common/planner_interface.hpp"

namespace automanip {
namespace planner {

/** @brief Interpolate base-frame waypoints, seeding each IK with its
 * predecessor and retrying a blocked step from ranked validated alternatives.
 */
class CartesianPlanner : public common::PlannerInterface {
 public:
  bool Init(const std::string&) override { return true; }

  /**
   * @brief Generate a geometric path and subdivide intervals whose joint
   * midpoint FK deviates from the requested Cartesian interpolation.
   * @param[in] request Ordered waypoints, optional final goal and runtime
   * scene.
   * @return Fraction counts equally weighted segments. On failure the response
   *         contains no executable trajectory.
   */
  proto::MotionPlanResponse Plan(const MotionPlanRequest& request) override;
};

}  // namespace planner
}  // namespace automanip
