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
 * @file sweep_path.hpp
 * @brief Connections between ordered cleaning passes.
 */

#ifndef AUTONOMY_TASK_NAVIGATION_COVERAGE_SWEEP_PATH_HPP_
#define AUTONOMY_TASK_NAVIGATION_COVERAGE_SWEEP_PATH_HPP_

#include "autonomy/task/navigation/coverage/types.hpp"

namespace autonomy::task::coverage {

/// Counts of accepted connections in the current sweep.
struct SweepTurns {
  int arcs{0};
  int pivots{0};
  int detours{0};
};

/**
 * @brief Connects ordered passes inside the specified free space.
 * @param[in] swaths Oriented passes in travel order.
 * @param[in] free Traversable polygons, including excluded holes.
 * @param[in] velocity Travel speed in metres per second.
 * @param[out] turns Connection counts for this sweep.
 * @param[in] robot Optional kinematic constraints.
 * @param[in] turn_planner Optional curve planner used with a robot model.
 * @throws RequestException If a blocked join has no traversable detour.
 */
F2CPath BuildSweepPath(const F2CSwaths& swaths, const F2CCells& free,
                       double velocity, SweepTurns& turns,
                       const F2CRobot* robot = nullptr,
                       f2c::pp::TurningBase* turn_planner = nullptr);

}  // namespace autonomy::task::coverage

#endif  // AUTONOMY_TASK_NAVIGATION_COVERAGE_SWEEP_PATH_HPP_
