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
 * @file costmap_reader.hpp
 * @brief Consumer-owned bridge from Costmap2D to an immutable route geometry.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_COSTMAP_READER_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_COSTMAP_READER_HPP_

#include <cstddef>
#include <mutex>
#include <string>

#include "autonomy/common/observation/data/map_reader.hpp"
#include "autonomy/planning/planner/far_planner/perception/costmap_read_metadata.hpp"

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
 * @class autonomy::planning::planner::far_planner::CostmapReader
 * @brief Serialize Costmap reads without changing native map ownership.
 *
 * The Costmap mutex is held only while copying geometry. Conversion and
 * observation bookkeeping run after the lock is released.
 */
class CostmapReader {
public:
    /**
     * @brief Construct a native map reader with bounded history.
     *
     * @param[in] maximum_cells Positive limit on accepted native cells and
     *            accumulated history.
     */
    explicit CostmapReader(std::size_t maximum_cells = 2000000);

    /**
     * @brief Copy native geometry under its mutex, then convert outside that lock.
     *
     * @param[in] costmap Existing native map owner; remains unmodified.
     * @param[in] frame_id Coordinate frame of the planar map.
     * @param[in] metadata Observation and fusion evidence, if supplied upstream.
     * @param[in] footprint_inflated True when collision geometry already
     *            accounts for the robot footprint.
     * @return Immutable view. `has_height_evidence` is false for this planar source.
     */
    perception::MapReadView Read(map::costmap_2d::Costmap2D& costmap,
                                 const std::string& frame_id,
                                 const CostmapReadMetadata& metadata = {},
                                 bool footprint_inflated = false);

private:
    std::size_t maximum_cells_;
    std::mutex mutex_;
    perception::MapReader reader_;
};

/**
 * @brief Compatibility alias used by existing Costmap snapshot tests.
 */
using MapHandlerCostmap = CostmapReader;

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_COSTMAP_READER_HPP_
