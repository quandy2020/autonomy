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
 * @file costmap_read_metadata.hpp
 * @brief Observation evidence supplied with a Costmap read.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_COSTMAP_READ_METADATA_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_COSTMAP_READ_METADATA_HPP_

#include <cstdint>

#include "autonomy/common/observation/data/map_reader.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::CostmapReadMetadata
 * @brief Alignment, stamp, and fusion evidence attached to a Costmap read.
 *
 * Fields stay public because FarPlanner::SetCostmapReadMetadata copies this
 * plugin type by value.
 */
class CostmapReadMetadata {
public:
    // Non-zero alignment id required by CostmapReader.
    std::uint64_t alignment_id = 1;
    // Observation source stamp in seconds.
    double observation_source_stamp = 0;
    // Observation cut copied into the map view.
    perception::ObservationCut observation_cut{};
    // True when upstream fusion confirmed the observation.
    bool fusion_confirmed = false;
    // Baseline cut used by recovery checks.
    perception::ObservationCut observation_baseline{};
    // Recovery generation copied into the map view.
    std::uint64_t observation_recovery_generation = 0;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_COSTMAP_READ_METADATA_HPP_
