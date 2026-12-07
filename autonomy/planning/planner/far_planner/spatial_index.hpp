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
 * @class autonomy::planning::planner::far_planner::EdgeSpatialIndex
 * @file spatial_index.hpp
 * @brief Bounded world-space edge lookup with checked bucket coordinates.
 */
#pragma once
#include <cstdint>
#include <map>
#include <set>
#include "autonomy/planning/planner/far_planner/visibility_graph.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
/**
 * @brief Exact closed-box intersections accelerated by a sparse bucket registry.
 */
class EdgeSpatialIndex {
public:
    /**
     * @brief Construct an index of edge influence bounds.
     * @param[in] bucket_size Positive bucket side length, in metres.
     */
    explicit EdgeSpatialIndex(double bucket_size = 2.0);
    /**
     * @brief Insert or replace the indexed geometry of one edge.
     * @param[in] edge Edge ID and padded world-space bounds.
     */
    void Insert(const VisibilityEdge& edge);
    /**
     * @brief Remove an edge from its spatial buckets.
     * @param[in] edge Edge ID to remove. An unknown ID has no effect.
     */
    void Erase(const EdgeId& edge);
    /**
     * @brief Find the indexed edges intersecting a world-space rectangle.
     * @param[in] region Closed query bounds in the same frame as the edges.
     * @return Unique IDs of the matching edges, including boundary contacts.
     */
    std::set<EdgeId> Query(const Bounds2d& region) const;
    /**
     * @brief Release all edge bounds and bucket memberships.
     */
    void Clear();
private:

    // Positive finite world-space width of one bucket.
    double bucket_size_;

    // Sparse memberships.
    std::map<std::pair<std::int64_t,std::int64_t>, std::set<EdgeId>> buckets_;

    // Validated exact boxes for final intersection filtering.
    std::map<EdgeId, Bounds2d> bounds_;
};
}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
