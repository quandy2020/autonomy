/*
 * Copyright 2026 Autodriver contributors duyongquan (quandy2020@126.com)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file route_geometry.hpp
 * @brief Preserve per-cell route geometry while joining coverage components.
 */

#ifndef AUTONOMY_TASK_NAVIGATION_COVERAGE_ROUTE_GEOMETRY_HPP_
#define AUTONOMY_TASK_NAVIGATION_COVERAGE_ROUTE_GEOMETRY_HPP_

#include <algorithm>
#include <cmath>

#include "autonomy/task/navigation/coverage/types.hpp"
namespace autonomy::task::coverage {

/// Append a pose using the parent path header and a planar yaw in radians.
inline void AppendPose(NavPath& path, double x, double y, double z, double yaw) {
  auto* stamped = path.add_poses();
  *stamped->mutable_header() = path.header();
  auto* pose = stamped->mutable_pose();
  auto* position = pose->mutable_position();
  position->set_x(x);
  position->set_y(y);
  position->set_z(z);
  auto* orientation = pose->mutable_orientation();
  orientation->set_z(std::sin(yaw / 2));
  orientation->set_w(std::cos(yaw / 2));
}

/// Preserve the projected elevation when exporting a coverage point.
inline void AppendPose(NavPath& path, const F2CPoint& point, double yaw) {
  AppendPose(path, point.GetX(), point.GetY(), point.GetZ(), yaw);
}

/**
 * @brief Intersect the departure ray with the arrival tangent in the XY plane.
 * @param[in] from Start point in metres.
 * @param[in] from_angle Departure heading in radians.
 * @param[in] to Destination in metres.
 * @param[in] to_angle Arrival heading in radians.
 * @param[in] require_forward_arrival Reject corners beyond the destination.
 * @return No point for nearly parallel tangents or an unusable departure.
 */
std::optional<F2CPoint> TurnControlPoint(const F2CPoint& from, double from_angle,
                                         const F2CPoint& to, double to_angle,
                                         bool require_forward_arrival);

/// Evaluate a planar quadratic turn at a normalized parameter in [0, 1].
inline F2CPoint SampleQuadraticTurn(const F2CPoint& from, const F2CPoint& control,
                                    const F2CPoint& to, double t) {
  const double u = 1.0 - t;
  return {u * u * from.GetX() + 2.0 * u * t * control.GetX() + t * t * to.GetX(),
          u * u * from.GetY() + 2.0 * u * t * control.GetY() + t * t * to.GetY()};
}

#define AWARN_UNUSED(...) \
  AWARN << "Coverage route used a checked geometry fallback"
/**
 * @brief Orders the swaths that belong to one cell into a route.
 * @param[in] cell Cell that bounds the travel area.
 * @param[in] swaths Swaths generated inside @p cell.
 * @param[in] turn_cost Relative cost of ending a pass versus travelling.
 * @param[in] route_type Route strategy selector (boustrophedon, TSP, ...).
 * @return Route covering every swath of the cell.
 */
F2CRoute RouteThroughCell(const Field& cell, const Swaths& swaths,
                          double turn_cost, const int& route_type);
F2CRoute StitchCellRoutes(const F2CCells&, const std::vector<F2CRoute>&,
                          const std::optional<F2CPoint>&, double, const int&);

/**
 * @brief Plan each nonempty cell separately, keeping route indices aligned.
 * @param[in] cells Decomposed work cells in input order.
 * @param[in] groups Swaths indexed by the same cell order.
 * @param[in] plan_cell Ordering strategy for one cell and its swaths.
 * @return One route slot per cell. Missing or empty groups leave an empty slot.
 */
template <typename Planner>
std::vector<F2CRoute> PlanCellRoutes(const F2CCells& cells,
                                     const F2CSwathsByCells& groups,
                                     const Planner& plan_cell) {
  const auto count = cells.size();
  std::vector<F2CRoute> routes(count);
  const auto matched = std::min(count, groups.size());
  for (size_t i = 0; i < matched; ++i) {
    const auto& swaths = groups.at(i);
    if (swaths.size() > 0) routes[i] = plan_cell(cells.GetGeometry(i), swaths);
  }
  return routes;
}

/**
 * @brief Rounds polyline corners with quadratic turns, preserving endpoints.
 * @param[in] path Input states in travel order.
 * @param[in] radius Maximum corner cutback in metres.
 * @param[in] step Target spacing of turn samples in metres.
 * @param[in] velocity Output speed in metres per second.
 * @return Smoothed geometry. The caller must validate obstacle clearance.
 */
F2CPath SmoothCorners(const F2CPath& path, double radius, double step,
                      double velocity);

/**
 * @brief Connects room path components using endpoint headings in radians.
 * @return Candidate geometry for the caller to check against the work area.
 */
F2CPath BuildRoomLink(const F2CPoint& from, double from_angle, const F2CPoint& to,
                      double to_angle, double turn_speed);

}  // namespace autonomy::task::coverage

#endif  // AUTONOMY_TASK_NAVIGATION_COVERAGE_ROUTE_GEOMETRY_HPP_
