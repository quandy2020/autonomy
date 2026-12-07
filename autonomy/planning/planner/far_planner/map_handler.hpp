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
 * @class autonomy::planning::planner::far_planner::MapHandler
 * @file map_handler.hpp
 * @brief Consumer-owned bridge from the existing Costmap to immutable route geometry.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include "autonomy/common/observation/data/map_reader.hpp"
#include "autonomy/planning/planner/far_planner/visibility_graph.hpp"

namespace autonomy {
namespace map {
namespace costmap_2d {
class Costmap2D;
}  // namespace costmap_2d
}  // namespace map
}  // namespace autonomy

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @brief Source evidence supplied by the localization/mapping integration owner.
 */
struct CostmapReadMetadata {
    // Map/odom alignment generation; publication is not a reset.
    std::uint64_t alignment_id = 1;

    // Actual observation time, or zero when unavailable.
    double observation_source_stamp = 0;

    // Independent processed sequence per sensor.
    perception::ObservationCut observation_cut{};

    // True only for verified upstream fusion acknowledgement.
    bool fusion_confirmed = false;

    // Excluded prefix of a verified replacement baseline.
    perception::ObservationCut observation_baseline{};

    // Genuine mapper recovery identity, not publication time.
    std::uint64_t observation_recovery_generation = 0;
};

/**
 * @brief Serialize map reads without modifying native map ownership or interfaces.
 */
class MapHandler {
public:
    /**
     * @brief Construct a native map reader with bounded history.
     * @param[in] maximum_cells Positive limit on accepted native cells and accumulated history.
     */
    explicit MapHandler(std::size_t maximum_cells = 2000000);

    /**
     * @brief Copy native geometry under its mutex, then convert outside that lock.
     * @param[in] costmap Existing native map owner; remains unmodified.
     * @param[in] frame_id Coordinate frame of the planar map.
     * @param[in] metadata Genuine observation/fusion evidence, if supplied upstream.
     * @param[in] footprint_inflated Input collision geometry already accounts for footprint.
     * @return Immutable view; has_height_evidence is false for this planar source.
     * @details Internal mutex serializes history commits. Read/publication time
     *          never replaces missing observation time or fusion evidence.
     */
    perception::MapReadView Read(map::costmap_2d::Costmap2D& costmap,
        const std::string& frame_id, const CostmapReadMetadata& metadata = {},
        bool footprint_inflated = false);

    /**
     * @brief FAR MapHandler::AdjustNodesHeight using measured floor evidence.
     * @param[in] view Snapshot whose GridCell::floor_height is authoritative.
     * @param[in] vehicle_height Platform height added to the floor, metres.
     * @param[in,out] graph Vertices in the local window receive height.
     */
    static void AdjustNodesHeight(const perception::MapReadView& view,
                                  double vehicle_height, VisibilityGraph* graph);

private:

    // Maximum admissible native snapshot/history extent.
    std::size_t maximum_cells_;

    // Serializes independent caller reads and history publication.
    std::mutex mutex_;

    // Consumer-owned revision and rolling-window history.
    perception::MapReader reader_;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
