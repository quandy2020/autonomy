/* Copyright 2026 Autodriver contributors. Licensed under Apache-2.0. */
/**
 * @file constrained_connection.hpp
 * @brief Validate turn connections against polygonal free space.
 */

#pragma once

#include "autonomy/planning/planner/fields2cover/path_planning/free_space.hpp"
#include "autonomy/planning/planner/fields2cover/path_planning/turning_base.hpp"

namespace autonomy::planning::planner::fields2cover::pp::detail {

/// Check continuity, curvature and optional free-space constraints.
bool ValidPath(const F2CPath& path, const F2CRobot& robot,
               const FreeSpace* free = nullptr);

/**
 * @brief Connect two poses without crossing the prepared field boundaries.
 * @throws std::runtime_error If no feasible connection is found within budget.
 */
F2CPath SearchConnection(const F2CRobot& robot, TurningBase& turn,
    const F2CPoint& start, double start_angle, const F2CPoint& goal,
    double goal_angle, const FreeSpace& free);

}  // namespace autonomy::planning::planner::fields2cover::pp::detail
