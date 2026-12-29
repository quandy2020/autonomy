/*
 * Copyright 2026 The Openbot Authors (duyongquan)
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
 * @file update_statistics.cpp
 * @brief Counters collected during one graph update (implementation).
 */

#include "autonomy/planning/planner/far_planner/graph/update_statistics.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

GraphUpdateStatistics::GraphUpdateStatistics() = default;

void GraphUpdateStatistics::Reset() {
    new_nodes_ = 0;
    new_navigation_points_ = 0;
    new_edges_ = 0;
    full_refresh_ = false;
    contour_edges_ = 0;
    active_nodes_ = 0;
    near_nodes_ = 0;
    wide_nodes_ = 0;
    covered_nodes_ = 0;
    finalized_nodes_ = 0;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
