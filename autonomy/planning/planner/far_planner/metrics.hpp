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
 * @file metrics.hpp
 * @brief Session counters for FAR graph updates and route queries.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_METRICS_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_METRICS_HPP_

#include <cstddef>
#include <cstdint>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::PlannerMetrics
 * @brief Counters accumulated by FarRoutePlanner for updates and queries.
 *
 * Fields stay public because FarRoutePlanner increments them in place.
 */
class PlannerMetrics {
public:
    // Number of accepted graph updates.
    std::uint64_t updates = 0;
    // Number of route queries, including failed ones.
    std::uint64_t queries = 0;
    // Duration of the last graph update in milliseconds.
    double last_update_ms = 0.0;
    // Sum of graph-update durations in milliseconds.
    double total_update_ms = 0.0;
    // Duration of the last route query in milliseconds.
    double last_query_ms = 0.0;
    // Sum of route-query durations in milliseconds.
    double total_query_ms = 0.0;
    // Vertex count of the last published graph.
    std::size_t nodes = 0;
    // Unique edge count of the last published graph.
    std::size_t edges = 0;
    // Covered-vertex count of the last update.
    std::size_t covered_nodes = 0;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_METRICS_HPP_
